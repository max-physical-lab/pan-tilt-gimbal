from __future__ import annotations

import json
import re
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from test_panel_fan_proxy import UpstreamHandler, running_server
from gimbal_panel import Handler as PanelHandler

V2 = Path(__file__).resolve().parents[1] / "web" / "v2"
MAX_LINES = 300


class SseUpstream(BaseHTTPRequestHandler):
    def do_GET(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.end_headers()
        self.wfile.write(b'data: {"status":"ok","cooling":{"id":"host"}}\n\n')
        self.wfile.flush()

    def log_message(self, format: str, *args: object) -> None:
        return


def test_v2_pages_modules_and_styles_are_served_and_traversal_is_refused() -> None:
    with running_server(PanelHandler) as panel:
        base = f"http://127.0.0.1:{panel.server_port}"
        for path, kind in (("/v2/motor-cooling.html", "text/html"), ("/v2/cooling/page.mjs", "text/javascript"), ("/v2/shell.css", "text/css")):
            with urlopen(base + path, timeout=2) as response:
                assert response.headers["Content-Type"].startswith(kind)
        for path in ("/v2/../gimbal_panel.html", "/v2/%2e%2e/gimbal_panel.html", "/v2/missing.mjs", "/v2/shell.mjs.bak"):
            with pytest.raises(HTTPError) as error:
                urlopen(base + path, timeout=2)
            assert error.value.code == 404


def test_cooling_api_and_stream_go_to_the_fan_service() -> None:
    with running_server(UpstreamHandler, "fan") as fan, running_server(SseUpstream) as sse, running_server(PanelHandler) as panel:
        panel.pi_url = "http://127.0.0.1:9"  # type: ignore[attr-defined]
        panel.fan_url = f"http://127.0.0.1:{fan.server_port}"  # type: ignore[attr-defined]
        base = f"http://127.0.0.1:{panel.server_port}"
        with urlopen(base + "/api/cooling/host/status", timeout=2) as response:
            assert json.load(response)["upstream"] == "fan"
        post = Request(base + "/api/cooling/motor/duty", b'{"duty_percent":12.5}', {"Content-Type": "application/json"}, method="POST")
        with urlopen(post, timeout=2) as response:
            assert json.load(response)["path"] == "/api/cooling/motor/duty"
        panel.fan_url = f"http://127.0.0.1:{sse.server_port}"  # type: ignore[attr-defined]
        with urlopen(base + "/api/cooling/host/stream", timeout=2) as response:
            assert response.headers["Content-Type"] == "text/event-stream"
            assert response.readline().startswith(b"data: ")


def test_every_v2_file_stays_within_the_line_budget() -> None:
    oversized = {str(p.relative_to(V2)): n for p in V2.rglob("*") if p.is_file() and (n := len(p.read_text().splitlines())) > MAX_LINES}
    assert oversized == {}


def test_v2_imports_resolve_to_existing_files() -> None:
    pattern = re.compile(r"""(?:import|from)\s[^'"]*['"](\.{1,2}/[^'"]+)['"]|href="([^"]+\.css)"|import\('(\.[^']+)'\)""")
    for path in V2.rglob("*"):
        if path.suffix not in {".mjs", ".html"}:
            continue
        for match in pattern.finditer(path.read_text()):
            target = next(group for group in match.groups() if group)
            assert (path.parent / target).resolve().is_file(), f"{path.relative_to(V2)} imports missing {target}"
