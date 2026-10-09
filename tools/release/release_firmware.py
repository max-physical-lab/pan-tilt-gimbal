"""Reviewed TFT firmware encoder verification (AST-pinned) and byte generation."""

from __future__ import annotations

import ast
if __package__:
    from .release_helpers import ReleaseError
else:
    from release_helpers import ReleaseError


def _body_without_docstring(function: ast.FunctionDef | ast.AsyncFunctionDef) -> list[ast.stmt]:
    body = function.body
    if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
        if isinstance(body[0].value.value, str):
            return body[1:]
    return body


def _ast_dump(node: ast.AST) -> str:
    return ast.dump(node, annotate_fields=True, include_attributes=False)


def _expected_function_body(source: str) -> list[ast.stmt]:
    module = ast.parse(source)
    function = module.body[0]
    assert isinstance(function, ast.FunctionDef)
    return function.body


_EXPECTED_ENCODER_BODY = _expected_function_body(
    """
def expected(commands=INIT_COMMANDS):
    encoded = bytearray(FIRMWARE_MAGIC)
    encoded.append(FIRMWARE_VERSION)
    for command, parameters in commands:
        if not 0 <= command <= 0xFF:
            raise ValueError(f"command byte out of range: {command}")
        if len(parameters) > 0xFF:
            raise ValueError("a command cannot have more than 255 parameters")
        encoded.extend((command, len(parameters)))
        encoded.extend(parameters)
    if len(encoded) == len(FIRMWARE_MAGIC) + 1:
        raise ValueError("at least one panel command is required")
    return bytes(encoded)
"""
)
_EXPECTED_BUILD_INIT_BODY = _expected_function_body(
    """
def expected(path):
    payload = encode_firmware()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        temporary.write_bytes(payload)
        os.chmod(temporary, 0o644)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)
"""
)
_EXPECTED_BUILD_INIT_BRANCH = ast.parse(
    """
if args.command == "build-init":
    build_init_file(args.output)
    print(f"Wrote {len(encode_firmware())} bytes of ST7789 initialization firmware to {args.output}")
    return 0
"""
).body[0]


def firmware_bytes_from_source(source: bytes) -> bytes:
    """Derive the binary without executing candidate release code."""
    try:
        module = ast.parse(source.decode("utf-8"))
    except (UnicodeDecodeError, SyntaxError) as error:
        raise ReleaseError(f"Cannot parse committed TFT source: {error}") from error

    assignments: dict[str, ast.expr] = {}
    functions: dict[str, ast.FunctionDef | ast.AsyncFunctionDef] = {}
    for node in module.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name):
                    assignments[target.id] = node.value
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.value is not None:
            assignments[node.target.id] = node.value
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            functions[node.name] = node

    try:
        magic = ast.literal_eval(assignments["FIRMWARE_MAGIC"])
        version = ast.literal_eval(assignments["FIRMWARE_VERSION"])
        commands = ast.literal_eval(assignments["INIT_COMMANDS"])
        encoder = functions["encode_firmware"]
        builder = functions["build_init_file"]
    except (KeyError, ValueError, TypeError) as error:
        raise ReleaseError("Committed TFT source does not expose the expected static firmware inputs.") from error

    if not isinstance(magic, bytes) or not isinstance(version, int) or not 0 <= version <= 255:
        raise ReleaseError("Committed TFT firmware header has an unsupported shape.")
    if not isinstance(commands, (tuple, list)) or not commands:
        raise ReleaseError("Committed TFT init command table is empty or malformed.")
    if len(encoder.args.args) != 1 or encoder.args.args[0].arg != "commands":
        raise ReleaseError("Committed TFT firmware encoder signature changed; release adapter review is required.")
    if len(encoder.args.defaults) != 1 or not isinstance(encoder.args.defaults[0], ast.Name):
        raise ReleaseError("Committed TFT firmware encoder default changed; release adapter review is required.")
    if encoder.args.defaults[0].id != "INIT_COMMANDS":
        raise ReleaseError("Committed TFT firmware encoder default changed; release adapter review is required.")
    if _ast_dump(ast.Module(body=_body_without_docstring(encoder), type_ignores=[])) != _ast_dump(
        ast.Module(body=_EXPECTED_ENCODER_BODY, type_ignores=[])
    ):
        raise ReleaseError("Committed TFT firmware encoder changed; release adapter review is required.")
    if _ast_dump(ast.Module(body=_body_without_docstring(builder), type_ignores=[])) != _ast_dump(
        ast.Module(body=_EXPECTED_BUILD_INIT_BODY, type_ignores=[])
    ):
        raise ReleaseError("Committed TFT firmware file writer changed; release adapter review is required.")

    build_init_entry = functions.get("main")
    if build_init_entry is None or not any(
        _ast_dump(node) == _ast_dump(_EXPECTED_BUILD_INIT_BRANCH) for node in ast.walk(build_init_entry)
    ):
        raise ReleaseError("Committed TFT build-init entry point changed; release adapter review is required.")

    encoded = bytearray(magic)
    encoded.append(version)
    for command, parameters in commands:
        if not isinstance(command, int) or not isinstance(parameters, bytes):
            raise ReleaseError("Committed TFT init command table contains a malformed entry.")
        if not 0 <= command <= 0xFF or len(parameters) > 0xFF:
            raise ReleaseError("Committed TFT init command is outside the supported byte range.")
        encoded.extend((command, len(parameters)))
        encoded.extend(parameters)
    if len(encoded) == len(magic) + 1:
        raise ReleaseError("Committed TFT init command table is empty.")
    return bytes(encoded)
