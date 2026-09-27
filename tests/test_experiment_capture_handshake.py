from __future__ import annotations

import json
import sys
import threading
import time
import uuid
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))

from gimbal_control_api import ApiState
from gimbal_imu_observer import ImuSample, Observer


def test_api_and_observer_complete_request_id_bound_capture_handshake(
    tmp_path: Path,
    monkeypatch,
) -> None:
    runtime_dir = tmp_path / "runtime"
    capture_root = tmp_path / "captures"
    request_path = runtime_dir / "experiment-capture-request.json"
    status_path = runtime_dir / "experiment-capture-status.json"
    monkeypatch.setattr("gimbal_control_api.IMU_EXPERIMENT_CAPTURE_REQUEST_PATH", request_path)
    monkeypatch.setattr("gimbal_control_api.IMU_EXPERIMENT_CAPTURE_STATUS_PATH", status_path)
    monkeypatch.setattr("gimbal_control_api.EXPERIMENT_CAPTURE_COMMAND_TIMEOUT", 1.0)
    monkeypatch.setattr("gimbal_control_api.EXPERIMENT_CAPTURE_POLL_SECONDS", 0.001)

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
        "gimbal": {"experiment": {"session_id": session_id, "state": "running"}},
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
