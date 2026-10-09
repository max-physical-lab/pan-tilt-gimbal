"""The panel pages (web/), loaded once at startup so the release identity pins every served byte."""

from __future__ import annotations

from pathlib import Path
from typing import NamedTuple

WEB_ROOT = Path(__file__).resolve().parents[3] / "web"
CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".mjs": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8"}


class WebAsset(NamedTuple):
    path: Path
    content_type: str
    body: bytes


def load_web_assets(root: Path = WEB_ROOT) -> dict[str, WebAsset]:
    """Map each request path (``/motor.html``, ``/motor/page.mjs``, ...) to its file; unlisted paths simply do not exist."""

    return {
        f"/{path.relative_to(root).as_posix()}": WebAsset(path, CONTENT_TYPES[path.suffix], path.read_bytes())
        for path in sorted(root.rglob("*"))
        if path.is_file() and path.suffix in CONTENT_TYPES
    }
