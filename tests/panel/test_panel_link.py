from __future__ import annotations

from pathlib import Path
import sys

ROOT = Path(__file__).parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from gimbal_panel import DIRECT_CABLE_HOST, classify_link  # noqa: E402

SELF = {"100.99.30.38"}


def test_cable_clients_arrive_as_the_panel_hosts_own_tailnet_address() -> None:
    assert classify_link("100.99.30.38", "127.0.0.1", SELF) == {"path": "cable", "client": "100.99.30.38"}


def test_clients_that_route_the_tailnet_address_over_the_cable_arrive_with_their_cable_address() -> None:
    assert classify_link("192.168.77.1", "127.0.0.1", SELF) == {"path": "cable", "client": "192.168.77.1"}


def test_tailnet_clients_arrive_as_their_own_tailnet_address() -> None:
    assert classify_link("100.79.106.79, 100.99.30.38", "127.0.0.1", SELF)["path"] == "tailnet"


def test_direct_loopback_requests_are_local_and_anything_else_is_unknown() -> None:
    assert classify_link("", "127.0.0.1", SELF)["path"] == "local"
    assert classify_link("203.0.113.9", "127.0.0.1", SELF)["path"] == "unknown"
    assert classify_link("not-an-ip", "127.0.0.1", SELF)["path"] == "unknown"


def test_panel_shows_link_type_and_latency_and_polls_inside_the_freshness_limit() -> None:
    link_card = (ROOT / "web" / "system" / "link-card.mjs").read_text(encoding="utf-8")
    system_model = (ROOT / "web" / "system" / "model.mjs").read_text(encoding="utf-8")
    motor_model = (ROOT / "web" / "motor" / "model.mjs").read_text(encoding="utf-8")
    interlocks = (ROOT / "web" / "motor" / "interlocks.mjs").read_text(encoding="utf-8")

    assert "api.get('/api/link')" in system_model
    assert "有線" in link_card and " ms" in link_card
    # worst status age = backend sample age (<1 s) + poll interval + round trip
    limit = float(interlocks.split("CONTROL_STATUS_FRESHNESS_LIMIT_SECONDS = ")[1].split(";")[0])
    interval = int(motor_model.split("const POLL_MS = ")[1].split(";")[0]) / 1000
    assert 1.0 + interval + 0.5 < limit


def test_direct_cable_listener_is_recognised_by_its_host_header() -> None:
    assert classify_link("", "127.0.0.1", SELF, DIRECT_CABLE_HOST)["path"] == "cable"
    assert classify_link("", "127.0.0.1", SELF, "lyra-monitor.tail8c391d.ts.net")["path"] == "local"


def test_status_polls_share_one_camera_readiness_probe(monkeypatch) -> None:
    import gimbal_panel

    calls: list[int] = []
    monkeypatch.setattr(gimbal_panel, "_camera_runtime_status", lambda: calls.append(1) or {"state": "active"})
    gimbal_panel._invalidate_camera_status_cache()
    for _ in range(5):
        assert gimbal_panel._camera_runtime_status_cached() == {"state": "active"}
    assert len(calls) == 1
    gimbal_panel._invalidate_camera_status_cache()
    gimbal_panel._camera_runtime_status_cached()
    assert len(calls) == 2
