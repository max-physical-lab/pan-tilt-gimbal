from __future__ import annotations

import json
import re
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import HTTPRedirectHandler, Request, build_opener, urlopen

import pytest

from test_panel_fan_proxy import UpstreamHandler, running_server
from gimbal_panel import Handler as PanelHandler
from waiting import LONGER_THAN_A_STOP

WEB = Path(__file__).resolve().parents[2] / "web"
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


def test_pages_modules_and_styles_are_served_and_traversal_is_refused() -> None:
    with running_server(PanelHandler) as panel:
        base = f"http://127.0.0.1:{panel.server_port}"
        for path, kind in (("/motor-cooling.html", "text/html"), ("/cooling/page.mjs", "text/javascript"), ("/shell.css", "text/css")):
            with urlopen(base + path, timeout=LONGER_THAN_A_STOP) as response:
                assert response.headers["Content-Type"].startswith(kind)
        for path in ("/%2e%2e/tools/gimbal_panel.py", "/missing.mjs", "/shell.mjs.bak", "/gimbal_panel.html"):
            with pytest.raises(HTTPError) as error:
                urlopen(base + path, timeout=LONGER_THAN_A_STOP)
            assert error.value.code == 404


def test_every_web_asset_is_served_unchanged_and_pinned_in_the_runtime_identity() -> None:
    with running_server(PanelHandler) as panel:
        base = f"http://127.0.0.1:{panel.server_port}"
        with urlopen(base + "/api/diagnostics/local-release", timeout=LONGER_THAN_A_STOP) as response:
            artifacts = json.load(response)["release"]["artifacts"]
        assets = [path for path in sorted(WEB.rglob("*")) if path.is_file() and path.suffix in {".html", ".mjs", ".css"}]
        assert assets
        for path in assets:
            with urlopen(base + "/" + path.relative_to(WEB).as_posix(), timeout=LONGER_THAN_A_STOP) as response:
                assert response.read() == path.read_bytes(), path
            assert artifacts[str(path.resolve())], path


def test_the_system_overview_is_the_home_page() -> None:
    with running_server(PanelHandler) as panel:
        base = f"http://127.0.0.1:{panel.server_port}"
        expected = (WEB / "system.html").read_bytes()
        for path in ("/", "/index.html", "/system.html"):
            with urlopen(base + path, timeout=LONGER_THAN_A_STOP) as response:
                assert response.headers["Content-Type"].startswith("text/html")
                assert response.read() == expected


def test_bookmarked_v2_urls_redirect_to_the_current_paths() -> None:
    class NoFollow(HTTPRedirectHandler):
        def redirect_request(self, *args, **kwargs):  # noqa: ANN002, ANN003
            return None

    with running_server(PanelHandler) as panel:
        base = f"http://127.0.0.1:{panel.server_port}"
        with pytest.raises(HTTPError) as error:
            build_opener(NoFollow).open(base + "/v2/motor.html", timeout=LONGER_THAN_A_STOP)
        assert error.value.code == 308
        assert error.value.headers["Location"] == "/motor.html"
        with pytest.raises(HTTPError) as missing:
            urlopen(base + "/v2/nothing.html", timeout=LONGER_THAN_A_STOP)
        assert missing.value.code == 404


def test_cooling_api_and_stream_go_to_the_fan_service() -> None:
    with running_server(UpstreamHandler, "fan") as fan, running_server(SseUpstream) as sse, running_server(PanelHandler) as panel:
        panel.pi_url = "http://127.0.0.1:9"  # type: ignore[attr-defined]
        panel.fan_url = f"http://127.0.0.1:{fan.server_port}"  # type: ignore[attr-defined]
        base = f"http://127.0.0.1:{panel.server_port}"
        with urlopen(base + "/api/cooling/host/status", timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["upstream"] == "fan"
        post = Request(base + "/api/cooling/motor/duty", b'{"duty_percent":12.5}', {"Content-Type": "application/json"}, method="POST")
        with urlopen(post, timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["path"] == "/api/cooling/motor/duty"
        panel.fan_url = f"http://127.0.0.1:{sse.server_port}"  # type: ignore[attr-defined]
        with urlopen(base + "/api/cooling/host/stream", timeout=LONGER_THAN_A_STOP) as response:
            assert response.headers["Content-Type"] == "text/event-stream"
            assert response.readline().startswith(b"data: ")


def test_every_web_file_stays_within_the_line_budget() -> None:
    oversized = {str(p.relative_to(WEB)): n for p in WEB.rglob("*") if p.is_file() and (n := len(p.read_text().splitlines())) > MAX_LINES}
    assert oversized == {}


def test_web_imports_resolve_to_existing_files() -> None:
    pattern = re.compile(r"""(?:import|from)\s[^'"]*['"](\.{1,2}/[^'"]+)['"]|href="([^"]+\.css)"|import\('(\.[^']+)'\)""")
    for path in WEB.rglob("*"):
        if path.suffix not in {".mjs", ".html"}:
            continue
        for match in pattern.finditer(path.read_text()):
            target = next(group for group in match.groups() if group)
            assert (path.parent / target).resolve().is_file(), f"{path.relative_to(WEB)} imports missing {target}"
