"""The v2 pages (web/v2), loaded once at startup so the release identity pins every served byte."""

from __future__ import annotations

from pathlib import Path
from typing import NamedTuple

V2_ROOT = Path(__file__).resolve().parents[3] / "web" / "v2"
CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".mjs": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8"}


class V2Asset(NamedTuple):
    path: Path
    content_type: str
    body: bytes


def load_v2_assets(root: Path = V2_ROOT) -> dict[str, V2Asset]:
    """Map each ``/v2/...`` request path to its file; unlisted paths simply do not exist."""

    return {
        f"/v2/{path.relative_to(root).as_posix()}": V2Asset(path, CONTENT_TYPES[path.suffix], path.read_bytes())
        for path in sorted(root.rglob("*"))
        if path.is_file() and path.suffix in CONTENT_TYPES
    }
