"""Tests for HTTP route handlers, diagnostics, study endpoints, and query validation."""

from __future__ import annotations

import json
import threading
from http import HTTPStatus
from pathlib import Path
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest
from control.motion_api_support import _capture_both_position_references, _mutation_headers, _serve_api, bare_api
from gimbalctl.motion.runtime import PlannedMotionRuntime
from waiting import LONGER_THAN_A_STOP, join


def test_invalid_trace_query_returns_400_instead_of_service_unavailable() -> None:
    state = SimpleNamespace(motion_runtime=PlannedMotionRuntime())
    server, thread, base_url = _serve_api(state)
    try:
        with pytest.raises(HTTPError) as error:
            urlopen(f"{base_url}/api/motion/position/speed-trace?axis=not-an-axis", timeout=LONGER_THAN_A_STOP)
        assert error.value.code == 400
        payload = json.loads(error.value.read())
        assert payload["error"] == "ValueError"
        assert "invalid literal" in payload["message"]
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_motor_subdivision_diagnostic_route_returns_axis_readback() -> None:
    state = SimpleNamespace(
        read_motor_subdivision=lambda axis: {
            "status": "ok",
            "node_id": axis,
            "motor_subdivision": 12,
        }
    )
    server, thread, base_url = _serve_api(state)
    try:
        with urlopen(f"{base_url}/api/diagnostics/motor-subdivision?axis=2", timeout=LONGER_THAN_A_STOP) as response:
            payload = json.loads(response.read())
        assert payload["node_id"] == 2
        assert payload["motor_subdivision"] == 12
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


@pytest.mark.parametrize("study", ("motion-speed-ladder", "motion-duration-study"))
def test_retired_study_routes_return_gone_and_cannot_start_or_cancel_motion(study: str) -> None:
    calls: list[object] = []
    state = SimpleNamespace(
        _motor_command_gate=threading.RLock(),
        stationary_capture_experiment_conflict=lambda: calls.append("preflight") or None,
    )
    server, thread, base_url = _serve_api(state)
    try:
        for route in (f"/api/experiment/{study}", f"/api/experiment/{study}/status"):
            for action in ("start", "cancel"):
                for headers in (_mutation_headers(), {"Content-Type": "application/json"}):
                    request = Request(
                        f"{base_url}{route}",
                        data=json.dumps({"action": action, "seed": 7}).encode(),
                        headers=headers,
                        method="POST",
                    )
                    with pytest.raises(HTTPError) as error:
                        urlopen(request, timeout=LONGER_THAN_A_STOP)
                    assert error.value.code == HTTPStatus.GONE
                    body = json.loads(error.value.read())
                    assert body["error"] == "study_retired"
                    assert body["replacement"] == "/api/experiment/phase1-rate-study"
            with pytest.raises(HTTPError) as error:
                urlopen(f"{base_url}{route}", timeout=LONGER_THAN_A_STOP)
            assert error.value.code == HTTPStatus.GONE
            assert json.loads(error.value.read())["error"] == "study_retired"
        assert calls == []
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_duration_study_manifest_and_artifact_routes_remain_read_only(tmp_path: Path) -> None:
    from gimbalctl.motion.studies.duration_archive import MotionDurationStudyArchiveReader

    session_id = "0b8cf2f1-6b0e-4a0c-9d2f-3f6c9d6a1e11"
    session = tmp_path / f"motion-duration-20261005T000000Z-{session_id}"
    session.mkdir()
    (session / "summary.json").write_text('{"historical": true}\n', encoding="utf-8")
    manifest = {
        "schema": "pan-tilt-gimbal.motion-duration-study.manifest.v1",
        "session_id": session_id,
        "artifacts": {"summary.json": {"sha256": "x"}},
    }
    (session / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    state = SimpleNamespace(motion_duration_study_archive=MotionDurationStudyArchiveReader(tmp_path))
    server, thread, base_url = _serve_api(state)
    try:
        with urlopen(
            f"{base_url}/api/experiment/motion-duration-study/manifest?session_id={session_id}",
            timeout=LONGER_THAN_A_STOP,
        ) as response:
            assert json.load(response)["manifest"] == manifest
        with urlopen(
            f"{base_url}/api/experiment/motion-duration-study/artifact?session_id={session_id}&path=summary.json",
            timeout=LONGER_THAN_A_STOP,
        ) as response:
            assert response.read() == b'{"historical": true}\n'
        with pytest.raises(HTTPError) as error:
            urlopen(
                f"{base_url}/api/experiment/motion-duration-study/artifact?session_id={session_id}&path=other.json",
                timeout=LONGER_THAN_A_STOP,
            )
        assert error.value.code == HTTPStatus.NOT_FOUND
        assert not hasattr(state, "motion_duration_study_runtime")
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_speed_ladder_manifest_and_artifact_routes_remain_read_only(tmp_path: Path) -> None:
    from gimbalctl.motion.studies.speed_ladder_archive import MotionSpeedLadderArchiveReader

    session_id = "f55d8d38-8ebf-4b55-87bf-9c75d06a5fd9"
    session = tmp_path / f"motion-speed-ladder-20261005T000000Z-{session_id}"
    session.mkdir()
    (session / "summary.json").write_text('{"historical": true}\n', encoding="utf-8")
    manifest = {
        "schema": "pan-tilt-gimbal.motion-speed-ladder.archive.v1",
        "session_id": session_id,
        "files": [{"path": "summary.json"}],
    }
    (session / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    state = SimpleNamespace(motion_speed_ladder_archive=MotionSpeedLadderArchiveReader(tmp_path))
    server, thread, base_url = _serve_api(state)
    try:
        with urlopen(
            f"{base_url}/api/experiment/motion-speed-ladder/manifest?session_id={session_id}",
            timeout=LONGER_THAN_A_STOP,
        ) as response:
            assert json.load(response)["manifest"] == manifest
        with urlopen(
            f"{base_url}/api/experiment/motion-speed-ladder/artifact?session_id={session_id}&path=summary.json",
            timeout=LONGER_THAN_A_STOP,
        ) as response:
            assert response.read() == b'{"historical": true}\n'
        assert not hasattr(state, "motion_speed_ladder_runtime")
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_limits_and_preview_routes_expose_the_runtime_and_apply_panel_changes() -> None:
    api = bare_api()
    _capture_both_position_references(api)
    server, thread, base_url = _serve_api(api)
    try:
        with urlopen(f"{base_url}/api/motion/limits", timeout=LONGER_THAN_A_STOP) as response:
            overview = json.load(response)
        pan = overview["axes"]["1"]
        assert pan["editable"] is True and pan["current"]["max_velocity_dps"] == 15.0
        assert pan["f5"]["driver_max_motor_rpm"] == 3000

        request = Request(
            f"{base_url}/api/motion/limits",
            data=json.dumps({"node_id": 1, "max_acceleration_dps2": 60.0, "max_jerk_dps3": 300.0}).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
            changed = json.load(response)
        assert changed["status"] == "ok" and changed["max_acceleration_dps2"] == 60.0
        with urlopen(f"{base_url}/api/motion/limits", timeout=LONGER_THAN_A_STOP) as response:
            assert json.load(response)["axes"]["1"]["current"]["max_jerk_dps3"] == 300.0

        too_high = Request(
            f"{base_url}/api/motion/limits",
            data=json.dumps({"node_id": 1, "max_velocity_dps": 5000}).encode(),
            headers=_mutation_headers(),
            method="POST",
        )
        with pytest.raises(HTTPError) as rejected:
            urlopen(too_high, timeout=LONGER_THAN_A_STOP)
        assert rejected.value.code in {400, 409}

        with urlopen(f"{base_url}/api/motion/position/preview?pan=30&tilt=20&t_ref=60&rate=100&points=120", timeout=LONGER_THAN_A_STOP) as response:
            preview = json.load(response)
        assert preview["status"] == "ok" and len(preview["time"]) == 120
        assert preview["axes"]["1"]["limits"]["max_acceleration_dps2"] == 60.0, "the preview uses the live limits"
        assert preview["axes"]["1"]["position"][-1] == pytest.approx(30.0, abs=1e-5)
        with pytest.raises(HTTPError) as bad:
            urlopen(f"{base_url}/api/motion/position/preview?pan=30&tilt=20&t_ref=60&rate=250", timeout=LONGER_THAN_A_STOP)
        assert bad.value.code == 400
    finally:
        server.shutdown()
        join(thread)
        server.server_close()
