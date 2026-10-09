from __future__ import annotations

import json
import threading
import time
import uuid
from pathlib import Path

from gimbal_control_api import ApiState
from gimbal_imu_observer import ImuSample, Observer
from control_runtime import state_experiment_capture


def test_api_and_observer_complete_request_id_bound_capture_handshake(
    tmp_path: Path,
    monkeypatch,
) -> None:
    runtime_dir = tmp_path / "runtime"
    capture_root = tmp_path / "captures"
    request_path = runtime_dir / "experiment-capture-request.json"
    status_path = runtime_dir / "experiment-capture-status.json"
    monkeypatch.setattr(state_experiment_capture, "IMU_EXPERIMENT_CAPTURE_REQUEST_PATH", request_path)
    monkeypatch.setattr(state_experiment_capture, "IMU_EXPERIMENT_CAPTURE_STATUS_PATH", status_path)
    monkeypatch.setattr(state_experiment_capture, "EXPERIMENT_CAPTURE_COMMAND_TIMEOUT", 1.0)
    monkeypatch.setattr(state_experiment_capture, "EXPERIMENT_CAPTURE_POLL_SECONDS", 0.001)

    api = object.__new__(ApiState)
    api._experiment_lock = threading.RLock()
    session_id = str(uuid.uuid4())
    api._experiment_session_id = session_id
    observer = Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "observer-events.jsonl",
        runtime_dir=runtime_dir,
        status_path=runtime_dir / "status.json",
        experiment_root=capture_root,
    )
    run_id = str(uuid.uuid4())
    observer.api.latest = {
        "received_monotonic": time.monotonic(),
        "gimbal": {
            "experiment": {"session_id": session_id, "state": "running"},
        },
    }
    metadata = {"purpose": "capture-handshake-test"}

    def roundtrip(action: str) -> dict[str, object]:
        result: list[dict[str, object]] = []
        errors: list[BaseException] = []

        def request() -> None:
            try:
                result.append(ApiState._experiment_imu_capture(api, action, run_id, session_id, metadata))
            except BaseException as exc:  # noqa: BLE001
                errors.append(exc)

        worker = threading.Thread(target=request)
        worker.start()
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            try:
                request_payload = json.loads(request_path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                request_payload = None
            if isinstance(request_payload, dict) and request_payload.get("action") == action:
                observer._handle_capture_request()
                break
            time.sleep(0.001)
        worker.join(timeout=1.5)
        assert not worker.is_alive(), f"API did not finish the {action} request"
        assert errors == []
        assert len(result) == 1
        assert result[0]["request_id"] == json.loads(status_path.read_text(encoding="utf-8"))["request_id"]
        assert result[0]["run_id"] == run_id
        return result[0]

    start = roundtrip("start")
    assert start["state"] == "capturing"
    observer._capture_imu_sample(ImuSample(
        monotonic=time.monotonic(),
        gyro_dps=(0.0, 0.0, 0.0),
        accel_g=(0.0, 0.0, 1.0),
        gyro_monotonic=time.monotonic(),
        accel_monotonic=time.monotonic(),
        i2c_read_seconds=0.001,
        gyro_raw=(0, 0, 0),
        accel_raw=(0, 0, 16384),
    ))
    stopped = roundtrip("stop")
    assert stopped["state"] == "complete"
    assert Path(str(stopped["path"])).is_file()


def test_capture_waits_for_api_snapshot_to_observe_new_session(tmp_path: Path) -> None:
    runtime_dir = tmp_path / "runtime"
    experiment_root = tmp_path / "captures"
    observer = Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "observer-events.jsonl",
        runtime_dir=runtime_dir,
        status_path=runtime_dir / "status.json",
        experiment_root=experiment_root,
    )
    request_id = str(uuid.uuid4())
    run_id = str(uuid.uuid4())
    session_id = str(uuid.uuid4())
    observer.api.latest = {
        "received_monotonic": time.monotonic(),
        "gimbal": {"experiment": {"session_id": str(uuid.uuid4()), "state": "failed"}},
    }
    observer.capture_request_path.parent.mkdir(parents=True)
    observer.capture_request_path.write_text(json.dumps({
        "request_id": request_id,
        "action": "start",
        "run_id": run_id,
        "session_id": session_id,
    }), encoding="utf-8")

    observer._handle_capture_request()
    status_path = runtime_dir / "experiment-capture-status.json"
    assert json.loads(status_path.read_text())["state"] == "waiting_for_api_status"
    assert not experiment_root.exists()

    observer.api.latest = {
        "received_monotonic": time.monotonic(),
        "gimbal": {},
    }
    observer._handle_capture_request()
    assert json.loads(status_path.read_text())["state"] == "waiting_for_api_status"
    assert not experiment_root.exists()

    observer.api.latest = {
        "received_monotonic": time.monotonic(),
        "gimbal": {"experiment": {"session_id": session_id, "state": "calibrating"}},
    }
    observer._handle_capture_request()
    assert json.loads(status_path.read_text())["state"] == "capturing"
    assert (experiment_root / run_id / "imu.jsonl").is_file()
    observer._finalize_capture("interrupted")
    assert observer._capture_file is None


def test_capture_rejects_a_different_active_api_session(tmp_path: Path) -> None:
    runtime_dir = tmp_path / "runtime"
    experiment_root = tmp_path / "captures"
    observer = Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "observer-events.jsonl",
        runtime_dir=runtime_dir,
        status_path=runtime_dir / "status.json",
        experiment_root=experiment_root,
    )
    request_id = str(uuid.uuid4())
    observer.capture_request_path.parent.mkdir(parents=True)
    observer.capture_request_path.write_text(json.dumps({
        "request_id": request_id,
        "action": "start",
        "run_id": str(uuid.uuid4()),
        "session_id": str(uuid.uuid4()),
    }), encoding="utf-8")
    observer.api.latest = {
        "received_monotonic": time.monotonic(),
        "gimbal": {"experiment": {"session_id": str(uuid.uuid4()), "state": "running"}},
    }

    observer._handle_capture_request()

    status = json.loads((runtime_dir / "experiment-capture-status.json").read_text())
    assert status["state"] == "error"
    assert "another experiment session" in status["error"]
    assert not experiment_root.exists()


def test_retired_speed_ladder_status_does_not_authorize_new_imu_capture(tmp_path: Path) -> None:
    runtime_dir = tmp_path / "runtime"
    experiment_root = tmp_path / "captures"
    observer = Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "observer-events.jsonl",
        runtime_dir=runtime_dir,
        status_path=runtime_dir / "status.json",
        experiment_root=experiment_root,
    )
    session_id = str(uuid.uuid4())
    observer.api.latest = {
        "received_monotonic": time.monotonic(),
        "gimbal": {
            "motion_speed_ladder": {
                "session_id": session_id,
                "state": "running",
            },
        },
    }
    observer.capture_request_path.parent.mkdir(parents=True)
    observer.capture_request_path.write_text(json.dumps({
        "request_id": str(uuid.uuid4()),
        "action": "start",
        "run_id": str(uuid.uuid4()),
        "session_id": session_id,
    }), encoding="utf-8")

    observer._handle_capture_request()

    capture_status = json.loads((runtime_dir / "experiment-capture-status.json").read_text())
    assert capture_status["state"] == "waiting_for_api_status"
    assert not experiment_root.exists()
