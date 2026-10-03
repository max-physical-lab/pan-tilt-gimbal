from __future__ import annotations

import ast
from collections import Counter
from dataclasses import dataclass
from importlib.util import resolve_name
from pathlib import Path


ROOT = Path(__file__).parents[1]
CONSTRUCTION_TARGETS = {
    "gimbalctl.can_owner_runtime.CanOwnerRuntime",
    "gimbalctl.gimbal_can.SlcanBus",
}


@dataclass(frozen=True)
class _CallSite:
    path: str
    scope: tuple[str, ...]
    line: int

    def describe(self) -> str:
        owner = ".".join(self.scope) or "module scope"
        return f"{self.path}:{self.line} ({owner})"


def _project_python_files() -> list[Path]:
    return sorted((*ROOT.joinpath("src/gimbalctl").rglob("*.py"), *ROOT.joinpath("tools").rglob("*.py")))


def _forbidden_package_imports() -> list[str]:
    forbidden_roots = {"tools", "web", "deploy"}
    violations: list[str] = []
    for path in sorted(ROOT.joinpath("src/gimbalctl").rglob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=path.as_posix())
        relative = path.relative_to(ROOT).as_posix()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                imported = [node.module]
            else:
                continue
            for module_name in imported:
                if module_name.split(".", maxsplit=1)[0] in forbidden_roots:
                    violations.append(f"{relative}:{node.lineno} imports {module_name}")
    return violations


def _module_package(path: Path) -> str | None:
    relative = path.relative_to(ROOT)
    if relative.parts[:2] != ("src", "gimbalctl"):
        return None
    if path.name == "__init__.py":
        return "gimbalctl"
    return "gimbalctl"


def _import_bindings(tree: ast.Module, path: Path) -> tuple[dict[str, str], dict[str, str]]:
    symbol_bindings: dict[str, str] = {}
    module_bindings: dict[str, str] = {}
    package = _module_package(path)

    for node in tree.body:
        if isinstance(node, ast.Import):
            for alias in node.names:
                local_name = alias.asname or alias.name.split(".", maxsplit=1)[0]
                target = alias.name if alias.asname else alias.name.split(".", maxsplit=1)[0]
                module_bindings[local_name] = target
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                if package is None:
                    continue
                relative_name = "." * node.level + (node.module or "")
                try:
                    module_name = resolve_name(relative_name, package)
                except ImportError:
                    continue
            else:
                module_name = node.module or ""
            for alias in node.names:
                if alias.name == "*":
                    continue
                local_name = alias.asname or alias.name
                symbol_bindings[local_name] = f"{module_name}.{alias.name}".strip(".")

    return symbol_bindings, module_bindings


def _canonical_expression(
    expression: ast.expr,
    *,
    symbol_bindings: dict[str, str],
    module_bindings: dict[str, str],
) -> str | None:
    parts: list[str] = []
    cursor = expression
    while isinstance(cursor, ast.Attribute):
        parts.append(cursor.attr)
        cursor = cursor.value
    if not isinstance(cursor, ast.Name):
        return None

    imported_symbol = symbol_bindings.get(cursor.id)
    if imported_symbol is not None:
        return ".".join((imported_symbol, *reversed(parts)))
    imported_module = module_bindings.get(cursor.id)
    if imported_module is not None:
        return ".".join((imported_module, *reversed(parts)))
    return None


def _construction_sites() -> dict[str, list[_CallSite]]:
    found = {target: [] for target in CONSTRUCTION_TARGETS}
    for path in _project_python_files():
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=path.as_posix())
        symbol_bindings, module_bindings = _import_bindings(tree, path)
        relative = path.relative_to(ROOT).as_posix()

        class ScopedCalls(ast.NodeVisitor):
            def __init__(self) -> None:
                self.scope: list[str] = []

            def visit_ClassDef(self, node: ast.ClassDef) -> None:
                self.scope.append(node.name)
                self.generic_visit(node)
                self.scope.pop()

            def visit_FunctionDef(self, node: ast.FunctionDef) -> None:
                self.scope.append(node.name)
                self.generic_visit(node)
                self.scope.pop()

            visit_AsyncFunctionDef = visit_FunctionDef

            def visit_Call(self, node: ast.Call) -> None:
                target = _canonical_expression(
                    node.func,
                    symbol_bindings=symbol_bindings,
                    module_bindings=module_bindings,
                )
                if target in found:
                    found[target].append(_CallSite(relative, tuple(self.scope), node.lineno))
                self.generic_visit(node)

        ScopedCalls().visit(tree)
    return found


def _assert_construction_sites(
    target: str,
    sites: list[_CallSite],
    *,
    permitted: set[tuple[str, tuple[str, ...]]],
    expected_counts: dict[tuple[str, tuple[str, ...]], int],
) -> None:
    unexpected = [site for site in sites if (site.path, site.scope) not in permitted]
    assert not unexpected, (
        f"Unexpected {target} construction site(s): "
        f"{', '.join(site.describe() for site in unexpected)}. "
        "Keep CAN construction in the reviewed owner composition point; update "
        "docs/software-architecture.md and this allowlist only with an explicit handoff/release review."
    )

    counts = Counter((site.path, site.scope) for site in sites)
    mismatches = [
        f"{path} ({'.'.join(scope)}): expected {expected}, found {counts[(path, scope)]}"
        for (path, scope), expected in expected_counts.items()
        if counts[(path, scope)] != expected
    ]
    assert not mismatches, (
        f"The explicit {target} construction contract changed: {'; '.join(mismatches)}. "
        "Review the owner lifecycle and update docs/software-architecture.md with the intentional design."
    )


def test_gimbalctl_does_not_import_composition_ui_or_deployment_layers() -> None:
    violations = _forbidden_package_imports()
    assert not violations, (
        "src/gimbalctl must not import tools, web, or deploy; keep dependencies flowing from "
        "entrypoints toward the reusable package. Move the dependency behind an injected port. "
        f"Forbidden imports: {'; '.join(violations)}"
    )


def test_production_can_owner_is_composed_only_by_api_bus_session() -> None:
    owner_site = ("tools/gimbal_control_api.py", ("ApiState", "bus_session"))
    sites = _construction_sites()["gimbalctl.can_owner_runtime.CanOwnerRuntime"]
    _assert_construction_sites(
        "CanOwnerRuntime",
        sites,
        permitted={owner_site},
        expected_counts={owner_site: 1},
    )


def test_slcan_transport_is_opened_only_by_api_or_standalone_probe() -> None:
    api_site = ("tools/gimbal_control_api.py", ("ApiState", "open_bus"))
    probe_site = ("tools/gimbal_can_probe.py", ("main",))
    sites = _construction_sites()["gimbalctl.gimbal_can.SlcanBus"]
    _assert_construction_sites(
        "SlcanBus",
        sites,
        permitted={api_site, probe_site},
        expected_counts={api_site: 1, probe_site: 1},
    )
