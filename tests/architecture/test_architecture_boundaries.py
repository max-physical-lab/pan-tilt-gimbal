from __future__ import annotations

import ast
from collections import Counter
from dataclasses import dataclass
from importlib.util import resolve_name
from pathlib import Path


ROOT = Path(__file__).parents[2]
CONSTRUCTORS = {
    "gimbalctl.can.owner_runtime.CanOwnerRuntime",
    "gimbalctl.can.bus.SlcanBus",
    "control_runtime.can_bus_session.CanBusSessionService",
    "gimbalctl.can.f5_pacer.F5Pacer",
}
CONSTRUCTOR_MODULES = {target.rpartition(".")[0] for target in CONSTRUCTORS}


@dataclass(frozen=True)
class CallSite:
    path: str
    scope: tuple[str, ...]
    line: int

    def describe(self) -> str:
        return f"{self.path}:{self.line} ({'.'.join(self.scope) or 'module scope'})"


def _project_files() -> list[Path]:
    return sorted((*ROOT.joinpath("src/gimbalctl").rglob("*.py"), *ROOT.joinpath("tools").rglob("*.py")))


def _api_state_modules() -> list[Path]:
    """ApiState is assembled from mixins; every state_*.py under control_runtime is part of its implementation."""
    return sorted(ROOT.joinpath("tools/control_runtime").glob("state_*.py"))


def _forbidden_package_imports() -> list[str]:
    violations = []
    for path in ROOT.joinpath("src/gimbalctl").rglob("*.py"):
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=path.as_posix())
        for node in ast.walk(tree):
            modules = (
                [alias.name for alias in node.names]
                if isinstance(node, ast.Import)
                else [node.module]
                if isinstance(node, ast.ImportFrom) and node.level == 0 and node.module
                else []
            )
            for module in modules:
                if module.split(".", maxsplit=1)[0] in {"tools", "web", "deploy"}:
                    violations.append(f"{path.relative_to(ROOT).as_posix()}:{node.lineno} imports {module}")
    return violations


def _package_for(path: Path) -> str | None:
    return "gimbalctl" if path.relative_to(ROOT).parts[:2] == ("src", "gimbalctl") else None


def _import_bindings(tree: ast.Module, path: Path) -> tuple[dict[str, str], dict[str, str]]:
    symbols: dict[str, str] = {}
    modules: dict[str, str] = {}
    package = _package_for(path)
    for node in tree.body:
        if isinstance(node, ast.Import):
            for alias in node.names:
                name = alias.asname or alias.name.split(".", maxsplit=1)[0]
                modules[name] = alias.name if alias.asname else name
        elif isinstance(node, ast.ImportFrom):
            module = node.module or ""
            if node.level:
                if not package:
                    continue
                try:
                    module = resolve_name("." * node.level + module, package)
                except ImportError:
                    continue
            for alias in node.names:
                if alias.name != "*":
                    symbols[alias.asname or alias.name] = f"{module}.{alias.name}".strip(".")
    return symbols, modules


def _canonical_call(expression: ast.expr, symbols: dict[str, str], modules: dict[str, str]) -> str | None:
    attributes = []
    while isinstance(expression, ast.Attribute):
        attributes.append(expression.attr)
        expression = expression.value
    if not isinstance(expression, ast.Name):
        return None
    base = symbols.get(expression.id, modules.get(expression.id))
    return ".".join((base, *reversed(attributes))) if base else None


def _function_locals(node: ast.FunctionDef | ast.AsyncFunctionDef) -> set[str]:
    args = (*node.args.posonlyargs, *node.args.args, *node.args.kwonlyargs)
    names = {arg.arg for arg in args}
    names.update(arg.arg for arg in (node.args.vararg, node.args.kwarg) if arg)

    class Locals(ast.NodeVisitor):
        def visit_Name(self, child: ast.Name) -> None:
            if isinstance(child.ctx, (ast.Store, ast.Del)):
                names.add(child.id)

        def visit_Import(self, child: ast.Import) -> None:
            names.update(alias.asname or alias.name.split(".", maxsplit=1)[0] for alias in child.names)

        def visit_ImportFrom(self, child: ast.ImportFrom) -> None:
            names.update(alias.asname or alias.name for alias in child.names if alias.name != "*")

        def visit_FunctionDef(self, child: ast.FunctionDef) -> None:
            names.add(child.name)

        visit_AsyncFunctionDef = visit_FunctionDef

        def visit_ClassDef(self, child: ast.ClassDef) -> None:
            names.add(child.name)

    assignments = Locals()
    for statement in node.body:
        assignments.visit(statement)
    return names


def _inspect_tree(tree: ast.Module, path: Path) -> tuple[dict[str, list[CallSite]], list[str]]:
    symbols, modules = _import_bindings(tree, path)
    sites = {target: [] for target in CONSTRUCTORS}
    local_imports: list[str] = []
    relative = path.relative_to(ROOT).as_posix()

    class Scan(ast.NodeVisitor):
        def __init__(self) -> None:
            self.scope: list[str] = []
            self.locals: list[set[str]] = []
            self.depth = 0

        def _visit_scope(self, name: str, body: list[ast.stmt], locals_: set[str] | None = None) -> None:
            self.scope.append(name)
            self.depth += 1
            if locals_ is not None:
                self.locals.append(locals_)
            for statement in body:
                self.visit(statement)
            if locals_ is not None:
                self.locals.pop()
            self.depth -= 1
            self.scope.pop()

        def visit_FunctionDef(self, node: ast.FunctionDef) -> None:
            for expression in (*node.decorator_list, *node.args.defaults, *[item for item in node.args.kw_defaults if item]):
                self.visit(expression)
            for arg in (*node.args.posonlyargs, *node.args.args, *node.args.kwonlyargs):
                if arg.annotation:
                    self.visit(arg.annotation)
            if node.returns:
                self.visit(node.returns)
            self._visit_scope(node.name, node.body, _function_locals(node))

        visit_AsyncFunctionDef = visit_FunctionDef

        def visit_ClassDef(self, node: ast.ClassDef) -> None:
            for expression in (*node.decorator_list, *node.bases, *(keyword.value for keyword in node.keywords)):
                self.visit(expression)
            self._visit_scope(node.name, node.body)

        def visit_Import(self, node: ast.Import) -> None:
            if self.depth:
                for alias in node.names:
                    if alias.name in CONSTRUCTOR_MODULES:
                        local_imports.append(f"{relative}:{node.lineno} local import of {alias.name}")

        def visit_ImportFrom(self, node: ast.ImportFrom) -> None:
            if not self.depth:
                return
            module = node.module or ""
            package = _package_for(path)
            if node.level and package:
                try:
                    module = resolve_name("." * node.level + module, package)
                except ImportError:
                    module = ""
            for alias in node.names:
                imported = f"{module}.{alias.name}".strip(".")
                if imported in CONSTRUCTORS or imported in CONSTRUCTOR_MODULES:
                    local_imports.append(f"{relative}:{node.lineno} local import of {imported}")

        def visit_Call(self, node: ast.Call) -> None:
            target = _canonical_call(node.func, symbols, modules)
            root = node.func
            while isinstance(root, ast.Attribute):
                root = root.value
            shadowed = set().union(*self.locals) if self.locals else set()
            if target in sites and not (isinstance(root, ast.Name) and root.id in shadowed):
                sites[target].append(CallSite(relative, tuple(self.scope), node.lineno))
            self.generic_visit(node)

    Scan().visit(tree)
    return sites, local_imports


def _construction_sites() -> tuple[dict[str, list[CallSite]], list[str]]:
    found = {target: [] for target in CONSTRUCTORS}
    imports = []
    for path in _project_files():
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=path.as_posix())
        sites, local_imports = _inspect_tree(tree, path)
        imports.extend(local_imports)
        for target in CONSTRUCTORS:
            found[target].extend(sites[target])
    return found, imports


def _assert_construction_sites(
    target: str,
    sites: list[CallSite],
    permitted: set[tuple[str, tuple[str, ...]]],
    expected_counts: dict[tuple[str, tuple[str, ...]], int],
) -> None:
    unexpected = [site for site in sites if (site.path, site.scope) not in permitted]
    assert not unexpected, (
        f"Unexpected {target} construction site(s): {', '.join(site.describe() for site in unexpected)}. "
        "Update docs/software-architecture.md and this allowlist only after reviewing CAN ownership."
    )
    counts = Counter((site.path, site.scope) for site in sites)
    mismatches = [
        f"{path} ({'.'.join(scope)}): expected {count}, found {counts[(path, scope)]}"
        for (path, scope), count in expected_counts.items()
        if counts[(path, scope)] != count
    ]
    assert not mismatches, f"The {target} construction contract changed: {'; '.join(mismatches)}."


def test_gimbalctl_does_not_import_composition_ui_or_deployment_layers() -> None:
    violations = _forbidden_package_imports()
    assert not violations, (
        "src/gimbalctl must not import tools, web, or deploy; keep dependencies flowing toward the package. "
        f"Forbidden imports: {'; '.join(violations)}"
    )


def test_can_constructors_use_only_reviewed_module_level_imports_and_sites() -> None:
    sites, imports = _construction_sites()
    assert not imports, f"CAN constructor imports must be module-level: {'; '.join(imports)}"
    api_owner = ("tools/control_runtime/can_bus_session.py", ("CanBusSessionService", "session"))
    api_session = ("tools/gimbal_control_api.py", ("ApiState", "__init__"))
    api_bus = ("tools/gimbal_control_api.py", ("ApiState", "open_bus"))
    probe = ("tools/diagnostics/can_probe.py", ("main",))
    _assert_construction_sites(
        "CanOwnerRuntime", sites["gimbalctl.can.owner_runtime.CanOwnerRuntime"], {api_owner}, {api_owner: 1}
    )
    _assert_construction_sites(
        "SlcanBus", sites["gimbalctl.can.bus.SlcanBus"], {api_bus, probe}, {api_bus: 1, probe: 1}
    )
    _assert_construction_sites(
        "CanBusSessionService",
        sites["control_runtime.can_bus_session.CanBusSessionService"],
        {api_session},
        {api_session: 1},
    )
    # The pacer child shares the bus fd, so only the session's start port
    # may spawn one (once per opened bus).
    api_pacer = ("tools/control_runtime/state_f5_stream.py", ("ApiStateF5StreamMixin", "_start_f5_pacer"))
    _assert_construction_sites("F5Pacer", sites["gimbalctl.can.f5_pacer.F5Pacer"], {api_pacer}, {api_pacer: 1})


def test_function_local_can_constructor_import_is_rejected() -> None:
    tree = ast.parse(
        "def open_bus():\n    from gimbalctl.can.bus import SlcanBus as Bus\n    return Bus()\n"
        "def open_alias():\n    import gimbalctl.can.bus as can\n    return can.SlcanBus()\n"
    )
    _, imports = _inspect_tree(tree, ROOT / "tools/example.py")
    assert imports == [
        "tools/example.py:2 local import of gimbalctl.can.bus.SlcanBus",
        "tools/example.py:5 local import of gimbalctl.can.bus",
    ]


def test_capture_reservation_state_has_one_production_owner() -> None:
    api_path = ROOT / "tools/gimbal_control_api.py"
    coordinator_path = ROOT / "tools/control_runtime/encoder_capture_coordinator.py"
    legacy_reads = []
    for path in ROOT.joinpath("tools").rglob("*.py"):
        if path in {api_path, coordinator_path, *_api_state_modules()}:
            continue
        if "_stationary_encoder_capture_reserved" in path.read_text(encoding="utf-8"):
            legacy_reads.append(path.relative_to(ROOT).as_posix())
    assert not legacy_reads, (
        "Production callers must use stationary_capture_reserved(); the old ApiState field is only a compatibility view: "
        f"{', '.join(legacy_reads)}"
    )

    coordinator_tree = ast.parse(coordinator_path.read_text(encoding="utf-8"))
    coordinator_names = {node.name for node in coordinator_tree.body if isinstance(node, ast.ClassDef)}
    assert "EncoderCaptureCoordinator" in coordinator_names
    assert not any(
        isinstance(node, ast.Name) and node.id == "ApiState"
        for node in ast.walk(coordinator_tree)
    ), "The capture coordinator must receive narrow ports, never ApiState."

    state_fields = {"_reserved", "_finalizer_thread", "_finalizer_lock", "_finalizer_source", "_finalizer_request_error"}
    state_writers = []
    for path in ROOT.joinpath("tools").rglob("*.py"):
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=path.as_posix())
        for node in ast.walk(tree):
            if not isinstance(node, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
                continue
            targets = node.targets if isinstance(node, ast.Assign) else [node.target]
            for target in targets:
                if isinstance(target, ast.Attribute) and target.attr in state_fields:
                    state_writers.append((path.relative_to(ROOT).as_posix(), target.attr))
    assert state_writers and {path for path, _field in state_writers} == {
        "tools/control_runtime/encoder_capture_coordinator.py"
    }, f"Capture reservation/finalizer state must be owned by the coordinator: {state_writers}"


def test_position_admission_is_owned_by_narrow_service_and_api_keeps_composition() -> None:
    service_path = ROOT / "tools/control_runtime/position_control_service.py"
    service_tree = ast.parse(service_path.read_text(encoding="utf-8"))
    assert not any(
        isinstance(node, ast.Name) and node.id == "ApiState"
        for node in ast.walk(service_tree)
    ), "Position control must receive narrow ports, never ApiState."
    assert not any(
        isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr in {"RLock", "Lock"}
        for node in ast.walk(service_tree)
    ), "ApiState owns the admission locks; the service only receives them."

    api_tree = ast.parse((ROOT / "tools/gimbal_control_api.py").read_text(encoding="utf-8"))
    api_state = next(
        node
        for node in api_tree.body
        if isinstance(node, ast.ClassDef) and node.name == "ApiState"
    )
    # Check position reference mixin as well
    position_reference_mixin_path = ROOT / "tools/control_runtime/state_position_reference.py"
    position_mixin_tree = ast.parse(position_reference_mixin_path.read_text(encoding="utf-8"))
    position_mixin = next(
        node
        for node in position_mixin_tree.body
        if isinstance(node, ast.ClassDef) and node.name == "ApiStatePositionReferenceMixin"
    )

    delegated_methods = {
        "set_planned_position_target",
        "set_planned_waypoints",
        "set_latest_planned_pose",
        "motion_path_status_snapshot",
        "set_planned_t_ref_path",
        "set_planned_position_update_rate",
        "stop_planned_position",
        "release_position_reference",
    }

    # Collect methods from both ApiState and the mixin
    all_methods = {node.name: node for node in api_state.body if isinstance(node, ast.FunctionDef)}
    all_methods.update({node.name: node for node in position_mixin.body if isinstance(node, ast.FunctionDef)})

    for name in delegated_methods:
        method = all_methods[name]
        assert len(method.body) == 1 and isinstance(method.body[0], ast.Return)
        call = method.body[0].value
        assert isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
        assert isinstance(call.func.value, ast.Attribute)
        assert call.func.value.attr == "position_control_service"
        assert call.func.attr == name


def test_speed_lease_authoritative_fields_are_owned_by_registry() -> None:
    owner = ROOT / "tools/control_runtime/speed_lease_registry.py"
    forbidden_fields = {
        "_speed_generation",
        "_speed_lease_until",
        "_speed_lease_speed",
        "_speed_heartbeat_at",
        "_speed_last_command_at",
    }
    violations = []
    for path in _project_files():
        if path == owner:
            continue
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=path.as_posix())
        for node in ast.walk(tree):
            if isinstance(node, ast.Attribute) and node.attr in forbidden_fields:
                violations.append(f"{path.relative_to(ROOT).as_posix()}:{node.lineno} {node.attr}")
    assert not violations, (
        "SpeedLeaseRegistry is the sole owner of generation, lease, expiry, heartbeat, and last-command state; "
        f"raw field accesses: {', '.join(violations)}"
    )


def test_can_enabled_cache_is_accessed_only_through_api_owner() -> None:
    api_path = ROOT / "tools/gimbal_control_api.py"
    violations = []
    for path in ROOT.joinpath("tools").rglob("*.py"):
        if path == api_path or path in _api_state_modules():
            continue
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=path.as_posix())
        for node in ast.walk(tree):
            if isinstance(node, ast.Attribute) and node.attr == "_can_enabled_cache":
                violations.append(f"{path.relative_to(ROOT).as_posix()}:{node.lineno}")
    assert not violations, (
        "The CAN-enable observation cache belongs to ApiState; callers must use its snapshot/read methods: "
        f"{', '.join(violations)}"
    )


def test_function_parameter_and_simple_local_shadow_module_constructor_aliases() -> None:
    tree = ast.parse(
        "from gimbalctl.can.bus import SlcanBus\n"
        "def parameter(SlcanBus):\n    return SlcanBus()\n"
        "def local():\n    SlcanBus = factory\n    return SlcanBus()\n"
        "def real_constructor():\n    return SlcanBus()\n"
    )
    sites, _ = _inspect_tree(tree, ROOT / "tools/example.py")
    assert [(site.scope[-1], site.line) for site in sites["gimbalctl.can.bus.SlcanBus"]] == [
        ("real_constructor", 8)
    ]


def test_api_state_init_only_references_defined_private_members() -> None:
    """A callback wired in __init__ must exist, or the service fails at startup."""

    tree = ast.parse((ROOT / "tools" / "gimbal_control_api.py").read_text(encoding="utf-8"))
    api_state = next(
        node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "ApiState"
    )
    defined = {
        node.name for node in api_state.body if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
    }
    for node in ast.walk(api_state):
        targets = node.targets if isinstance(node, ast.Assign) else [getattr(node, "target", None)]
        for target in targets:
            if (
                isinstance(target, ast.Attribute)
                and isinstance(target.value, ast.Name)
                and target.value.id == "self"
            ):
                defined.add(target.attr)

    # ApiState's methods and attributes also come from its mixin classes.
    for mixin_path in _api_state_modules():
        mixin_tree = ast.parse(mixin_path.read_text(encoding="utf-8"))
        for node in mixin_tree.body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                defined.add(node.name)
            elif isinstance(node, ast.ClassDef):
                # Collect methods from mixin classes
                for subnode in node.body:
                    if isinstance(subnode, (ast.FunctionDef, ast.AsyncFunctionDef)):
                        defined.add(subnode.name)
                # Also collect attributes assigned to self in the mixin
                for subnode in ast.walk(node):
                    if isinstance(subnode, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
                        targets = subnode.targets if isinstance(subnode, ast.Assign) else [getattr(subnode, "target", None)]
                        for target in targets:
                            if (
                                isinstance(target, ast.Attribute)
                                and isinstance(target.value, ast.Name)
                                and target.value.id == "self"
                            ):
                                defined.add(target.attr)

    init = next(
        node for node in api_state.body if isinstance(node, ast.FunctionDef) and node.name == "__init__"
    )
    missing = sorted(
        {
            node.attr
            for node in ast.walk(init)
            if isinstance(node, ast.Attribute)
            and isinstance(node.ctx, ast.Load)
            and isinstance(node.value, ast.Name)
            and node.value.id == "self"
            and node.attr.startswith("_")
            and node.attr not in defined
        }
    )
    assert missing == []


def test_collaborators_only_reach_private_api_state_members_that_exist() -> None:
    """Adapters reach ApiState privates by name; a removed member must fail here, not on hardware."""

    tree = ast.parse((ROOT / "tools" / "gimbal_control_api.py").read_text(encoding="utf-8"))
    api_state = next(
        node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "ApiState"
    )
    defined = {
        node.name for node in api_state.body if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
    }
    for node in ast.walk(api_state):
        if (
            isinstance(node, ast.Attribute)
            and isinstance(node.ctx, ast.Store)
            and isinstance(node.value, ast.Name)
            and node.value.id == "self"
        ):
            defined.add(node.attr)
    missing = []
    for path in ROOT.joinpath("tools").glob("*.py"):
        # The facade/core bind ``api`` to the module, not an ApiState instance.
        if path.name in {"gimbal_control_api.py", "gimbal_control_api_facade.py", "gimbal_control_core.py"}:
            continue
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if not (isinstance(node, ast.Attribute) and node.attr.startswith("_")):
                continue
            holder = node.value
            is_api = (isinstance(holder, ast.Name) and holder.id == "api") or (
                isinstance(holder, ast.Attribute) and holder.attr == "_api"
            )
            if is_api and node.attr not in defined:
                missing.append(f"{path.name}:{node.lineno} {node.attr}")
    assert missing == []


# Gate 5 size review: files above this length need a recorded ceiling. The
# ceiling is a ratchet, not an architecture verdict; lower it when a file shrinks
# and split a file when a new owner, reason to change or test boundary appears.
REVIEW_LINE_THRESHOLD = 500
REVIEWED_LARGE_MODULES = {
    "tools/release/deploy_fan_api.py": 1760,
    "tools/release/deploy_control_runtime.py": 1745,
    "tools/release/deploy_camera_stream.py": 1570,
    "tools/release/deploy_host_journal.py": 1060,
    "tools/gimbal_control_api.py": 1560,
    "tools/gimbal_tft_display.py": 1570,
    "tools/release/deploy_tft_status.py": 1480,
    "tools/release/deploy_tailnet_panel.py": 1420,
    "tools/release/deploy_imu_observer.py": 1360,
    "tools/gimbal_panel.py": 975,
    "tools/release/release_components.py": 905,
    "tools/release/runtime_status.py": 960,
    "tools/release/release_manifest.py": 865,
    "src/gimbalctl/encoder/auto_return_capture.py": 800,
    "tools/release/release_apply.py": 775,
    "src/gimbalctl/hardware/fan.py": 540,
    "tools/gimbal_imu_observer.py": 670,
    "src/gimbalctl/hardware/fan_outputs.py": 580,
    "src/gimbalctl/encoder/stationary_capture.py": 650,
    "src/gimbalctl/phase1/archive/store.py": 620,
    "tools/release/release_paths.py": 635,
    "src/gimbalctl/hardware/power_monitor.py": 545,
    "tools/release/release_remote.py": 600,
    "tools/control_runtime/state_motion_loop.py": 590,
    "tools/reports/encoder_log_report.py": 590,
    "src/gimbalctl/can/rx_dispatcher.py": 580,
    "tools/release/release_rollback.py": 575,
    "src/gimbalctl/motion/send_trace.py": 560,
    "src/gimbalctl/phase1/evidence/window.py": 560,
    "src/gimbalctl/sweep/runtime_cells.py": 556,
    "tools/control_runtime/state_speed_safety.py": 550,
    "src/gimbalctl/motion/position_controller.py": 610,
    "tools/reports/sweep_report.py": 543,
    "tools/control_runtime/state_position_reference.py": 540,
    "src/gimbalctl/can/owner_runtime.py": 520,
    "src/gimbalctl/motion/runtime_telemetry.py": 520,
    "src/gimbalctl/motion/operator_path.py": 510,
    "src/gimbalctl/motion/pointing_geometry.py": 510,
    "src/gimbalctl/phase1/session_recorder.py": 510,
}


def _line_count(path: str) -> int:
    return len(ROOT.joinpath(path).read_text(encoding="utf-8").splitlines())


def test_large_production_modules_stay_within_reviewed_ceilings() -> None:
    large = {
        path.relative_to(ROOT).as_posix(): _line_count(path.relative_to(ROOT).as_posix())
        for path in _project_files()
        if _line_count(path.relative_to(ROOT).as_posix()) > REVIEW_LINE_THRESHOLD
    }
    unreviewed = sorted(set(large) - set(REVIEWED_LARGE_MODULES))
    over_ceiling = sorted(
        f"{path} ({lines} > {REVIEWED_LARGE_MODULES[path]})"
        for path, lines in large.items()
        if path in REVIEWED_LARGE_MODULES and lines > REVIEWED_LARGE_MODULES[path]
    )
    stale = sorted(set(REVIEWED_LARGE_MODULES) - set(large))
    assert not unreviewed, f"new modules above {REVIEW_LINE_THRESHOLD} lines need a reviewed ceiling: {unreviewed}"
    assert not over_ceiling, f"modules grew past their reviewed ceiling: {over_ceiling}"
    assert not stale, f"drop entries for modules now within the threshold or removed: {stale}"
