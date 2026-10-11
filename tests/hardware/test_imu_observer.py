from __future__ import annotations

import ctypes
import hashlib
import importlib.util
import json
import math
import sys
import time
import uuid
from pathlib import Path

import pytest

_TOOLS_PATH = Path(__file__).parents[2] / "tools"
sys.path.insert(0, str(_TOOLS_PATH))

_MODULE_PATH = _TOOLS_PATH / "gimbal_imu_observer.py"
_SPEC = importlib.util.spec_from_file_location("gimbal_imu_observer", _MODULE_PATH)
assert _SPEC is not None and _SPEC.loader is not None
observer = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = observer
_SPEC.loader.exec_module(observer)

# noqa: E402 imports below depend on sys.path setup
from gimbalctl.hardware.imu import decode_ready_sample  # noqa: E402
from imu_observer import observation_support  # noqa: E402
from imu_observer.config import (  # noqa: E402
    CAPTURE_OWNER_MAX_AGE_SECONDS,
    CTRL1_XL,
    CTRL2_G,
    CTRL3_C,
    I2C_ADDRESS,
    I2C_M_RD,
    I2C_RDWR,
    IMU_CONFIGURATION,
    JOURNAL_KEEP_RECORDS,
    JOURNAL_MAX_BYTES,
    OUTX_L_G,
    OUTX_L_XL,
    STATUS_REGISTER,
    WHO_AM_I_LSM6DS3,
    WHO_AM_I_REGISTER,
)
from imu_observer.i2c_driver import I2CDevice, I2CRdwrData, LSM6DS3, _LIBC  # noqa: E402

# Re-export constants and classes from moved modules for test compatibility
observer.I2C_ADDRESS = I2C_ADDRESS
observer.I2C_RDWR = I2C_RDWR
observer.I2C_M_RD = I2C_M_RD
observer.STATUS_REGISTER = STATUS_REGISTER
observer.OUTX_L_G = OUTX_L_G
observer.OUTX_L_XL = OUTX_L_XL
observer.CTRL1_XL = CTRL1_XL
observer.CTRL2_G = CTRL2_G
observer.CTRL3_C = CTRL3_C
observer.WHO_AM_I_REGISTER = WHO_AM_I_REGISTER
observer.WHO_AM_I_LSM6DS3 = WHO_AM_I_LSM6DS3
observer.IMU_CONFIGURATION = IMU_CONFIGURATION
observer.CAPTURE_OWNER_MAX_AGE_SECONDS = CAPTURE_OWNER_MAX_AGE_SECONDS
observer.JOURNAL_MAX_BYTES = JOURNAL_MAX_BYTES
observer.JOURNAL_KEEP_RECORDS = JOURNAL_KEEP_RECORDS
observer.I2CDevice = I2CDevice
observer.I2CRdwrData = I2CRdwrData
observer.LSM6DS3 = LSM6DS3
observer._LIBC = _LIBC
observer.decode_ready_sample = decode_ready_sample
observer.EventJournal = observation_support.EventJournal
observer.hashlib = hashlib


def _sensor_block(words: list[int]) -> bytes:
    block = bytearray(6)
    for index, value in enumerate(words):
        unsigned = value & 0xFFFF
        block[index * 2] = unsigned & 0xFF
        block[index * 2 + 1] = unsigned >> 8
    return bytes(block)


def _imu_samples(*, start: float, duration: float = 5.1, gyro=(0.2, -0.1, 8.0)) -> list[observer.ImuSample]:
    count = int(duration * 52) + 1
    return [
        observer.ImuSample(
            monotonic=start + index / 52,
            gyro_dps=gyro,
            accel_g=(0.0, 0.0, 1.0),
            gyro_monotonic=start + index / 52,
            accel_monotonic=start + index / 52,
        )
        for index in range(count)
    ]


def _api_sample(
    received: float,
    *,
    count: int = 100,
    tilt_count: int = 50,
    speed: int | None = 0,
) -> dict:
    axis = {
        "node_id": 1,
        "name": "Pan",
        "online": True,
        "speed_rpm": speed,
        "encoder_cumulative_counts": count,
    }
    tilt = {
        "node_id": 2,
        "name": "Tilt",
        "online": True,
        "speed_rpm": 0,
        "encoder_cumulative_counts": tilt_count,
    }
    return {
        "received_monotonic": received,
        "gimbal": {
            "status_age_seconds": 0.2,
            "axes": [axis, tilt],
            "safety": {"axes": {"1": {"active": False}, "2": {"active": False}}},
        },
    }


def test_observer_status_includes_the_process_release_identity(tmp_path: Path) -> None:
    runtime_dir = tmp_path / "runtime"
    identity = {
        "release_id": "a" * 64,
        "component": "imu-observer",
        "artifact_sha256": "b" * 64,
        "process_started_at": "2026-09-28T00:00:00Z",
    }
    instance = observer.Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "events.jsonl",
        runtime_dir=runtime_dir,
        status_path=runtime_dir / "status.json",
        runtime_identity=identity,
    )

    instance._write_status({"state": "sampling_52hz"})

    payload = json.loads((runtime_dir / "status.json").read_text(encoding="utf-8"))
    assert payload["runtime_release"] == identity
    assert payload["state"] == "sampling_52hz"


def test_decode_ready_sample_keeps_gyro_and_accel_data_independent() -> None:
    sample = observer.decode_ready_sample(
        0x02,
        _sensor_block([100, -200, 32767]),
        None,
        gyro_monotonic=12.5,
        accel_monotonic=None,
        i2c_read_seconds=0.002,
    )
    assert sample is not None
    assert sample.monotonic == 12.5
    assert sample.gyro_dps == pytest.approx((0.875, -1.75, 32767 * observer.GYRO_DPS_PER_LSB))
    assert sample.gyro_raw == (100, -200, 32767)
    assert sample.accel_g is None
    assert sample.accel_raw is None
    assert sample.i2c_read_seconds == 0.002
    accel = observer.decode_ready_sample(
        0x01,
        None,
        _sensor_block([-16384, 0, 16384]),
        gyro_monotonic=None,
        accel_monotonic=13.0,
    )
    assert accel is not None
    assert accel.gyro_dps is None
    assert accel.accel_g == pytest.approx((-16384 * observer.ACCEL_G_PER_LSB, 0.0, 16384 * observer.ACCEL_G_PER_LSB))
    assert accel.accel_raw == (-16384, 0, 16384)
    assert observer.decode_ready_sample(
        0,
        None,
        None,
        gyro_monotonic=None,
        accel_monotonic=None,
    ) is None


def test_experiment_capture_preserves_raw_counts_and_finalizes_with_hash(tmp_path: Path) -> None:
    run_id = "018f47b2-22a4-7cc0-9f2a-bb683e3cdb51"
    session_id = str(uuid.uuid4())
    start_request_id = str(uuid.uuid4())
    stop_request_id = str(uuid.uuid4())
    runtime_dir = tmp_path / "runtime"
    experiment_root = tmp_path / "experiments"
    instance = observer.Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "events.jsonl",
        runtime_dir=runtime_dir,
        status_path=runtime_dir / "status.json",
        experiment_root=experiment_root,
    )
    request_path = runtime_dir / "experiment-capture-request.json"
    request_path.parent.mkdir(parents=True)
    instance.api.latest = {
        "received_monotonic": time.monotonic(),
        "gimbal": {"experiment": {"session_id": session_id, "state": "running"}},
    }
    request_path.write_text(json.dumps({
        "request_id": start_request_id,
        "action": "start",
        "run_id": run_id,
        "session_id": session_id,
    }), encoding="utf-8")

    instance._handle_capture_request()
    start_status = json.loads((runtime_dir / "experiment-capture-status.json").read_text())
    assert start_status["request_id"] == start_request_id
    assert start_status["state"] == "capturing"
    instance._capture_imu_sample(observer.ImuSample(
        monotonic=12.5,
        gyro_dps=(0.875, -1.75, 2.625),
        accel_g=(0.0, 0.0, 1.0),
        gyro_monotonic=12.5,
        accel_monotonic=12.5,
        i2c_read_seconds=0.001,
        gyro_raw=(100, -200, 300),
        accel_raw=(0, 0, 16384),
    ))
    request_path.write_text(json.dumps({
        "request_id": stop_request_id,
        "action": "stop",
        "run_id": run_id,
        "session_id": session_id,
    }), encoding="utf-8")
    instance._handle_capture_request()

    run_dir = experiment_root / run_id
    records = [json.loads(line) for line in (run_dir / "imu.jsonl").read_text().splitlines()]
    capture_status = json.loads((runtime_dir / "experiment-capture-status.json").read_text())
    assert records == [{
        "monotonic": 12.5,
        "gyro_monotonic": 12.5,
        "gyro_raw": [100, -200, 300],
        "gyro_dps": [0.875, -1.75, 2.625],
        "accel_monotonic": 12.5,
        "accel_raw": [0, 0, 16384],
        "accel_g": [0.0, 0.0, 1.0],
        "i2c_read_seconds": 0.001,
    }]
    assert capture_status["state"] == "complete"
    assert capture_status["request_id"] == stop_request_id
    assert capture_status["sample_count"] == 1
    assert capture_status["sha256"] == observer.hashlib.sha256((run_dir / "imu.jsonl").read_bytes()).hexdigest()


def test_experiment_capture_waits_for_live_api_owner_and_closes_confirmed_orphan(tmp_path: Path) -> None:
    runtime_dir = tmp_path / "runtime"
    experiment_root = tmp_path / "experiments"
    instance = observer.Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "events.jsonl",
        runtime_dir=runtime_dir,
        status_path=runtime_dir / "status.json",
        experiment_root=experiment_root,
    )
    request_path = runtime_dir / "experiment-capture-request.json"
    request_path.parent.mkdir(parents=True)
    request_id = str(uuid.uuid4())
    run_id = str(uuid.uuid4())
    session_id = str(uuid.uuid4())
    request_path.write_text(json.dumps({
        "request_id": request_id,
        "action": "start",
        "run_id": run_id,
        "session_id": session_id,
    }), encoding="utf-8")

    instance._handle_capture_request()
    status_path = runtime_dir / "experiment-capture-status.json"
    assert json.loads(status_path.read_text())["state"] == "waiting_for_api_status"
    assert not experiment_root.exists()

    instance.api.latest = {
        "received_monotonic": time.monotonic(),
        "gimbal": {"experiment": {"session_id": session_id, "state": "running"}},
    }
    instance._handle_capture_request()
    assert json.loads(status_path.read_text())["state"] == "capturing"

    # A single stale API sample is unknown, not evidence that ownership ended.
    instance.api.latest = {
        "received_monotonic": time.monotonic() - observer.CAPTURE_OWNER_MAX_AGE_SECONDS - 1.0,
        "gimbal": {"experiment": {"session_id": session_id, "state": "running"}},
    }
    instance._close_orphaned_capture_if_needed()
    assert instance._capture_file is not None
    assert json.loads(status_path.read_text())["state"] == "capturing"

    instance.api.latest = {
        "received_monotonic": time.monotonic(),
        "gimbal": {"experiment": {"session_id": session_id, "state": "idle"}},
    }
    instance._close_orphaned_capture_if_needed()
    final_status = json.loads(status_path.read_text())
    assert final_status["state"] == "orphaned"
    assert "no longer live" in final_status["error"]
    assert Path(final_status["path"]).is_file()


def test_experiment_capture_rejects_path_injection_and_does_not_create_files(tmp_path: Path) -> None:
    runtime_dir = tmp_path / "runtime"
    experiment_root = tmp_path / "experiments"
    instance = observer.Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "events.jsonl",
        runtime_dir=runtime_dir,
        status_path=runtime_dir / "status.json",
        experiment_root=experiment_root,
    )
    request_path = runtime_dir / "experiment-capture-request.json"
    request_path.parent.mkdir(parents=True)
    request_path.write_text(json.dumps({
        "request_id": str(uuid.uuid4()),
        "action": "start",
        "run_id": "../../escape",
        "session_id": str(uuid.uuid4()),
    }), encoding="utf-8")

    instance._handle_capture_request()

    capture_status = json.loads((runtime_dir / "experiment-capture-status.json").read_text())
    assert capture_status["state"] == "error"
    assert observer.Observer._valid_capture_request_id(capture_status["request_id"])
    assert capture_status["error"] == "invalid_run_id"
    assert not experiment_root.exists()


def test_window_summary_reports_real_sample_rate_and_gaps() -> None:
    samples = _imu_samples(start=10.0, duration=1.0)
    metrics = observer.summarize_window(
        samples,
        baseline_gyro_dps=None,
        baseline_gravity_g=None,
    )
    assert metrics["observed_sample_rate_hz"] == pytest.approx(52.0)
    assert metrics["accel_sample_rate_hz"] == pytest.approx(52.0)
    assert metrics["max_sample_gap_seconds"] == pytest.approx(1 / 52, abs=0.0001)
    assert metrics["mean_i2c_read_ms"] == 0.0


def test_window_summary_times_independent_gyro_and_accelerometer_samples() -> None:
    start = 20.0
    samples = [
        observer.ImuSample(
            monotonic=start + index / 52,
            gyro_dps=(0.0, 0.0, 0.0) if index % 2 == 0 else None,
            accel_g=(0.0, 0.0, 1.0),
            gyro_monotonic=start + index / 52 if index % 2 == 0 else None,
            accel_monotonic=start + index / 52,
        )
        for index in range(53)
    ]

    metrics = observer.summarize_window(
        samples,
        baseline_gyro_dps=None,
        baseline_gravity_g=None,
    )

    assert metrics["gyro_sample_count"] == 27
    assert metrics["accel_sample_count"] == 53
    assert metrics["gyro_sample_rate_hz"] == pytest.approx(26.0)
    assert metrics["accel_sample_rate_hz"] == pytest.approx(52.0)


def test_pan_rotation_about_gravity_is_removed_from_tilt_rate() -> None:
    samples = _imu_samples(start=30.0, duration=1.0, gyro=(0.0, 0.0, 12.0))
    metrics = observer.summarize_window(
        samples,
        baseline_gyro_dps=(0.0, 0.0, 0.0),
        baseline_gravity_g=(0.0, 0.0, 1.0),
    )

    assert metrics["gyro_change_peak_dps"] == pytest.approx(12.0)
    assert metrics["gyro_tilt_change_peak_dps"] == pytest.approx(0.0)


def test_tilt_rate_keeps_components_perpendicular_to_gravity() -> None:
    samples = _imu_samples(start=40.0, duration=1.0, gyro=(3.0, 4.0, 12.0))
    metrics = observer.summarize_window(
        samples,
        baseline_gyro_dps=(0.0, 0.0, 0.0),
        baseline_gravity_g=(0.0, 0.0, 1.0),
    )

    assert metrics["gyro_tilt_change_peak_dps"] == pytest.approx(5.0)
    assert metrics["gyro_tilt_variation_peak_dps"] == pytest.approx(5.0)


def test_peak_gravity_angle_catches_oscillation_hidden_by_window_mean() -> None:
    angle = math.radians(10.0)
    samples = [
        observer.ImuSample(
            monotonic=50.0 + index / 52,
            gyro_dps=(0.0, 0.0, 0.0),
            accel_g=(0.0, sign * math.sin(angle), math.cos(angle)),
            gyro_monotonic=50.0 + index / 52,
            accel_monotonic=50.0 + index / 52,
        )
        for index, sign in enumerate([1, -1] * 26)
    ]
    metrics = observer.summarize_window(
        samples,
        baseline_gyro_dps=(0.0, 0.0, 0.0),
        baseline_gravity_g=(0.0, 0.0, 1.0),
    )

    assert metrics["gravity_direction_change_degrees"] == pytest.approx(0.0, abs=0.1)
    assert metrics["gravity_direction_change_peak_degrees"] == pytest.approx(10.0)


def test_i2c_read_registers_builds_combined_read_transfer(monkeypatch) -> None:
    device = object.__new__(observer.I2CDevice)
    device.path = "/dev/i2c-1"
    device.address = observer.I2C_ADDRESS
    device.fd = 123

    def fake_ioctl(fd: int, command: int, request_pointer) -> int:
        assert fd == 123
        assert command == observer.I2C_RDWR
        request = ctypes.cast(
            request_pointer,
            ctypes.POINTER(observer.I2CRdwrData),
        ).contents
        assert request.count == 2
        assert request.messages[0].length == 1
        assert request.messages[0].buffer[0] == observer.STATUS_REGISTER
        assert request.messages[1].flags == observer.I2C_M_RD
        for index, value in enumerate(range(16)):
            request.messages[1].buffer[index] = value
        return 2

    monkeypatch.setattr(observer._LIBC, "ioctl", fake_ioctl)
    assert device.read_registers(observer.STATUS_REGISTER, 16) == bytes(range(16))


@pytest.mark.parametrize(
    ("status", "expected_registers"),
    [
        (0x02, [observer.STATUS_REGISTER, observer.OUTX_L_G]),
        (0x01, [observer.STATUS_REGISTER, observer.OUTX_L_XL]),
        (0x03, [observer.STATUS_REGISTER, observer.OUTX_L_G, observer.OUTX_L_XL]),
        (0x00, [observer.STATUS_REGISTER]),
    ],
)
def test_sensor_reads_only_channels_whose_data_ready_flags_are_set(status, expected_registers) -> None:
    class FakeI2C:
        def __init__(self) -> None:
            self.registers_read: list[int] = []

        def read_registers(self, register: int, length: int) -> bytes:
            self.registers_read.append(register)
            if register == observer.STATUS_REGISTER:
                return bytes([status])
            return bytes(6)

    i2c = FakeI2C()
    sensor = object.__new__(observer.LSM6DS3)
    sensor.i2c = i2c

    result = sensor.read_sample()

    assert i2c.registers_read == expected_registers
    assert (result is not None) == bool(status & 0x03)


def test_observer_broadcasts_each_52hz_sensor_sample_without_five_second_aggregation(tmp_path: Path) -> None:
    assert observer.SAMPLE_POLL_SECONDS == pytest.approx(1 / 104)
    instance = observer.Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "events.jsonl",
        runtime_dir=tmp_path / "runtime",
        status_path=tmp_path / "runtime" / "status.json",
    )
    instance._handle_capture_request = lambda: None
    instance._close_orphaned_capture_if_needed = lambda: None
    instance._capture_imu_sample = lambda _sample: None
    instance._observe_window = lambda *_args: None
    instance._write_status = lambda _details: None

    class TimedSensor:
        def __init__(self) -> None:
            self.sample_count = 0
            self.next_ready_at = time.monotonic()

        def read_sample(self) -> observer.ImuSample | None:
            now = time.monotonic()
            if now < self.next_ready_at:
                return None
            self.sample_count += 1
            self.next_ready_at += 1 / 52
            if self.sample_count >= 52:
                instance.stop_event.set()
            return observer.ImuSample(
                monotonic=now,
                gyro_dps=(1.0, 2.0, 3.0),
                accel_g=(0.0, 0.0, 1.0),
                gyro_monotonic=now,
                accel_monotonic=now,
            )

    subscriber = instance.sample_stream.subscribe()
    instance._sample_loop(TimedSensor())
    received = [subscriber.get_nowait()[0] for _ in range(subscriber.qsize())]

    assert len(received) == 52
    assert [sample["sequence"] for sample in received] == list(range(1, 53))
    assert 48 <= received[-1]["observed_rate_hz"] <= 56


def test_sensor_configuration_is_restored_on_clean_exit(tmp_path: Path) -> None:
    class FakeI2C:
        def __init__(self) -> None:
            self.registers = {
                observer.WHO_AM_I_REGISTER: observer.WHO_AM_I_LSM6DS3,
                observer.CTRL1_XL: 0,
                observer.CTRL2_G: 0,
                observer.CTRL3_C: 0,
            }

        def read_registers(self, register: int, length: int) -> bytes:
            return bytes(self.registers[register + offset] for offset in range(length))

        def write_register(self, register: int, value: int) -> None:
            self.registers[register] = value

    i2c = FakeI2C()
    sensor = observer.LSM6DS3(i2c, tmp_path / "runtime")

    sensor.configure()
    assert sensor.configured
    assert {register: i2c.registers[register] for register in observer.IMU_CONFIGURATION} == observer.IMU_CONFIGURATION
    assert sensor.state_path.exists()

    sensor.restore()
    assert not sensor.configured
    assert {register: i2c.registers[register] for register in observer.IMU_CONFIGURATION} == {
        observer.CTRL1_XL: 0,
        observer.CTRL2_G: 0,
        observer.CTRL3_C: 0,
    }
    assert not sensor.state_path.exists()


def test_deployment_isolated_from_motor_api_and_gpio() -> None:
    repo_root = Path(__file__).parents[2]
    service = (repo_root / "deploy" / "units" / "pan-tilt-gimbal-imu-observer.service").read_text(encoding="utf-8")
    deploy = (repo_root / "deploy" / "installers" / "deploy-gimbal-imu-observer.sh").read_text(encoding="utf-8")

    assert "/home/chenliangyu/pan-tilt-gimbal/current/tools/gimbal_imu_observer.py" in service
    assert "/dev/i2c-1" in service
    assert "GPIO" not in service.upper()
    assert "CAN" not in service.upper()
    assert "Refusing legacy observer deployment" in deploy
    assert "exit 64" in deploy
    assert "systemctl" not in deploy
    assert "pinctrl set" not in deploy


def test_constant_large_gyro_offset_is_not_itself_motion() -> None:
    metrics = {
        "gyro_change_peak_dps": 0.1,
        "gyro_tilt_change_peak_dps": 0.1,
        "gravity_direction_change_degrees": 0.2,
        "gravity_direction_change_peak_degrees": 0.2,
        "accel_deviation_from_baseline_g": 0.001,
        "gyro_sigma_norm_dps": 0.01,
        "gyro_raw_peak_dps": 8.1,
    }
    classification, encoder_motion, imu_motion = observer.classify_evidence(
        encoder_delta_counts=0,
        speed_rpm=0,
        imu_baseline_valid=True,
        metrics=metrics,
    )
    assert (classification, encoder_motion, imu_motion) == (
        "no_motion_signal_in_window",
        False,
        False,
    )


def test_encoder_motion_is_detected_even_when_imu_is_quiet() -> None:
    classification, encoder_motion, imu_motion = observer.classify_evidence(
        encoder_delta_counts=4,
        speed_rpm=0,
        imu_baseline_valid=True,
        metrics={
            "gyro_change_peak_dps": 0.1,
            "gyro_tilt_change_peak_dps": 0.1,
            "gravity_direction_change_degrees": 0.2,
            "gravity_direction_change_peak_degrees": 0.2,
            "accel_deviation_from_baseline_g": 0.001,
        },
    )
    assert (classification, encoder_motion, imu_motion) == (
        "encoder_activity_only",
        True,
        False,
    )


def test_imu_activity_without_encoder_is_not_attributed_to_a_cause() -> None:
    classification, encoder_motion, imu_motion = observer.classify_evidence(
        encoder_delta_counts=0,
        speed_rpm=0,
        imu_baseline_valid=True,
        metrics={
            "gyro_change_peak_dps": 3.0,
            "gyro_tilt_change_peak_dps": 3.0,
            "gravity_direction_change_degrees": 0.2,
            "gravity_direction_change_peak_degrees": 0.2,
            "accel_deviation_from_baseline_g": 0.001,
        },
    )
    assert classification == "imu_activity_without_encoder_change"
    assert not encoder_motion
    assert imu_motion


def test_pan_yaw_does_not_trigger_tilt_classification() -> None:
    classification, encoder_motion, imu_motion = observer.classify_evidence(
        encoder_delta_counts=0,
        speed_rpm=0,
        imu_baseline_valid=True,
        metrics={
            "gyro_change_peak_dps": 12.0,
            "gyro_tilt_change_peak_dps": 0.0,
            "gravity_direction_change_degrees": 0.0,
            "gravity_direction_change_peak_degrees": 0.0,
            "accel_deviation_from_baseline_g": 0.0,
        },
    )
    assert (classification, encoder_motion, imu_motion) == (
        "no_motion_signal_in_window",
        False,
        False,
    )


def test_peak_tilt_is_classified_even_when_window_mean_cancels() -> None:
    classification, encoder_motion, imu_motion = observer.classify_evidence(
        encoder_delta_counts=0,
        speed_rpm=0,
        imu_baseline_valid=True,
        metrics={
            "gyro_tilt_change_peak_dps": 0.0,
            "gravity_direction_change_degrees": 0.0,
            "gravity_direction_change_peak_degrees": 10.0,
            "accel_deviation_from_baseline_g": 0.0,
        },
    )
    assert (classification, encoder_motion, imu_motion) == (
        "imu_activity_without_encoder_change",
        False,
        True,
    )


def test_unbaselined_pan_yaw_variation_is_projected_out() -> None:
    classification, encoder_motion, imu_motion = observer.classify_evidence(
        encoder_delta_counts=0,
        speed_rpm=0,
        imu_baseline_valid=False,
        metrics={
            "gyro_sigma_norm_dps": 12.0,
            "gyro_tilt_variation_peak_dps": 0.0,
        },
    )
    assert (classification, encoder_motion, imu_motion) == (
        "imu_baseline_unavailable",
        False,
        False,
    )


def test_stale_imu_is_reported_as_unavailable_not_as_stillness() -> None:
    metrics = {
        "gyro_change_peak_dps": 0.0,
        "gyro_tilt_change_peak_dps": 0.0,
        "gravity_direction_change_degrees": 0.0,
        "gravity_direction_change_peak_degrees": 0.0,
        "accel_deviation_from_baseline_g": 0.0,
        "gyro_sigma_norm_dps": 0.0,
    }
    classification, encoder_motion, imu_motion = observer.classify_evidence(
        encoder_delta_counts=0,
        speed_rpm=0,
        imu_baseline_valid=True,
        gyro_data_fresh=False,
        accel_data_fresh=False,
        metrics=metrics,
    )
    assert classification == "imu_data_stale"
    assert not encoder_motion
    assert not imu_motion

    classification, encoder_motion, imu_motion = observer.classify_evidence(
        encoder_delta_counts=5,
        speed_rpm=0,
        imu_baseline_valid=True,
        gyro_data_fresh=False,
        accel_data_fresh=False,
        metrics=metrics,
    )
    assert classification == "encoder_activity_imu_data_stale"
    assert encoder_motion
    assert not imu_motion


def test_channel_freshness_requires_enough_recent_measurements() -> None:
    now = 100.0
    enough_samples = _imu_samples(start=now - 0.5, duration=0.5)
    assert observer.imu_channel_is_fresh(
        enough_samples,
        channel="gyro_dps",
        now=now,
        last_sample_monotonic=now - 0.01,
    )
    assert observer.imu_channel_is_fresh(
        enough_samples,
        channel="accel_g",
        now=now,
        last_sample_monotonic=now - 0.01,
    )
    assert not observer.imu_channel_is_fresh(
        enough_samples[:5],
        channel="gyro_dps",
        now=now,
        last_sample_monotonic=now - 0.01,
    )
    assert not observer.imu_channel_is_fresh(
        enough_samples,
        channel="gyro_dps",
        now=now,
        last_sample_monotonic=now - 0.2,
    )


def test_baseline_uses_fresh_api_samples_from_matching_time_window() -> None:
    now = time.monotonic()
    samples = _imu_samples(start=now - 5.1)
    history = [_api_sample(now - 4.5 + index * 0.75) for index in range(7)]

    baseline = observer._stationary_baseline(samples, history)

    assert baseline is not None
    assert baseline[0][2] == 8.0
    assert baseline[1] == (0.0, 0.0, 1.0)


def test_baseline_rejects_old_or_incomplete_encoder_evidence() -> None:
    now = time.monotonic()
    samples = _imu_samples(start=now - 5.1)
    old_history = [_api_sample(now - 40 + index * 0.75) for index in range(7)]
    incomplete_history = [_api_sample(now - 4.5 + index * 0.75, speed=None) for index in range(7)]

    assert observer._stationary_baseline(samples, old_history) is None
    assert observer._stationary_baseline(samples, incomplete_history) is None


def test_baseline_requires_both_motor_axes_to_be_stationary() -> None:
    now = time.monotonic()
    samples = _imu_samples(start=now - 5.1)
    history = [_api_sample(now - 4.5 + index * 0.75) for index in range(7)]
    for item in history:
        item["gimbal"]["axes"][1]["speed_rpm"] = 5

    assert observer._stationary_baseline(samples, history) is None


def test_baseline_rejects_tilt_encoder_drift_even_if_reported_speed_is_zero() -> None:
    now = time.monotonic()
    samples = _imu_samples(start=now - 5.1)
    history = [
        _api_sample(now - 4.5 + index * 0.75, tilt_count=50 + index * 5)
        for index in range(7)
    ]

    assert observer._stationary_baseline(samples, history) is None


def _unpowered(item: dict) -> dict:
    """The API's view with the motor supply off: axes offline, no encoder evidence."""
    item["gimbal"]["motor_power"] = {"enabled": False}
    for axis in item["gimbal"]["axes"]:
        axis.update(online=False, speed_rpm=0, encoder_cumulative_counts=None)
    return item


def test_baseline_forms_from_the_imu_alone_while_the_motor_supply_is_off() -> None:
    now = time.monotonic()
    samples = _imu_samples(start=now - 5.1)
    history = [_unpowered(_api_sample(now - 4.5 + index * 0.75)) for index in range(7)]

    baseline = observer._stationary_baseline(samples, history)

    assert baseline is not None
    assert baseline[1] == (0.0, 0.0, 1.0)


def test_unpowered_baseline_still_rejects_a_platform_that_is_being_moved() -> None:
    now = time.monotonic()
    samples = _imu_samples(start=now - 5.1)
    for index, sample in enumerate(samples):
        samples[index] = observer.ImuSample(
            monotonic=sample.monotonic,
            gyro_dps=(40.0 if index % 2 else -40.0, 0.0, 0.0),
            accel_g=sample.accel_g,
            gyro_monotonic=sample.gyro_monotonic,
            accel_monotonic=sample.accel_monotonic,
        )
    history = [_unpowered(_api_sample(now - 4.5 + index * 0.75)) for index in range(7)]

    assert observer._stationary_baseline(samples, history) is None


def test_baseline_keeps_the_encoder_gate_when_power_was_on_or_unknown() -> None:
    now = time.monotonic()
    samples = _imu_samples(start=now - 5.1)
    mixed = [_api_sample(now - 4.5 + index * 0.75) for index in range(7)]
    for item in mixed[:4]:
        _unpowered(item)
    unknown = [_unpowered(_api_sample(now - 4.5 + index * 0.75)) for index in range(7)]
    for item in unknown:
        del item["gimbal"]["motor_power"]

    assert observer._stationary_baseline(samples, mixed) is None
    assert observer._stationary_baseline(samples, unknown) is None


def test_gimbal_freshness_adds_receive_delay_and_server_snapshot_age(monkeypatch) -> None:
    now = time.monotonic()
    observation = {
        "received_monotonic": now - 1.0,
        "gimbal": {"status_age_seconds": 0.6},
    }
    monkeypatch.setattr(observer.time, "monotonic", lambda: now)

    assert observer._fresh_gimbal(observation) is None


def test_encoder_event_keeps_triggering_delta_samples_and_data_gaps(tmp_path: Path, monkeypatch) -> None:
    class FakeApi:
        latest: dict | None = None

        def snapshot(self):
            return self.latest, [], None

    instance = observer.Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "events.jsonl",
        runtime_dir=tmp_path / "runtime",
        status_path=tmp_path / "status.json",
    )
    instance.api = FakeApi()
    instance.baseline_gyro = (0.2, -0.1, 8.0)
    instance.baseline_gravity = (0.0, 0.0, 1.0)
    instance.previous_encoder = 100
    monkeypatch.setattr(observer, "EVENT_QUIET_SECONDS", 0.0)

    def observe(count: int | None) -> None:
        at = time.monotonic()
        instance.api.latest = _api_sample(at, count=count) if count is not None else None
        instance.last_gyro_sample_monotonic = at - 0.01
        instance.last_accel_sample_monotonic = at - 0.01
        window = _imu_samples(start=at - 0.98, duration=0.90)
        instance._observe_window(at, window, window)

    observe(115)
    observe(120)
    observe(120)
    observe(None)

    # The missing encoder window is unknown, not proof that motion stopped.
    assert instance.encoder_active_since is not None
    assert instance.encoder_observation_gap_open

    observe(120)
    observe(120)
    observe(120)
    records = [
        json.loads(line)
        for line in (tmp_path / "events.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    start_event = next(record for record in records if record["event"] == "encoder_motion_observed")
    end_event = next(record for record in records if record["event"] == "encoder_motion_window_ended")
    motion_samples = [record for record in records if record["event"] == "encoder_motion_sample"]

    assert start_event["details"]["start_encoder_counts"] == 100
    assert start_event["details"]["trigger_encoder_delta_counts"] == 15
    assert end_event["details"]["net_encoder_delta_counts"] == 20
    assert end_event["details"]["net_motor_degrees"] == pytest.approx(20 * 360 / 16384, abs=0.001)
    assert any(record["event"] == "encoder_observation_gap" for record in records)
    assert any(record["event"] == "encoder_observation_recovered" for record in records)
    assert any(
        sample["details"]["pan"]["encoder_cumulative_counts"] == 120
        and sample["details"]["motion_detected_this_window"]
        for sample in motion_samples
    )
    assert instance.encoder_active_since is None


def test_journal_retention_is_bounded_by_bytes_and_record_count(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.setattr(observation_support, "JOURNAL_MAX_BYTES", 500)
    monkeypatch.setattr(observation_support, "JOURNAL_KEEP_RECORDS", 3)
    journal = observer.EventJournal(tmp_path / "events.jsonl")

    for index in range(12):
        journal.append("test", {"index": index, "padding": "x" * 80})

    lines = journal.path.read_text(encoding="utf-8").splitlines()
    assert journal.path.stat().st_size <= observer.JOURNAL_MAX_BYTES
    assert 1 <= len(lines) <= observer.JOURNAL_KEEP_RECORDS
    assert [json.loads(line)["details"]["index"] for line in lines] == sorted(
        json.loads(line)["details"]["index"] for line in lines
    )


def test_observer_deployment_uses_atomic_runtime_and_never_cuts_gpio17() -> None:
    repo_root = Path(__file__).parents[2]
    deploy = (repo_root / "deploy" / "installers" / "deploy-gimbal-imu-observer.sh").read_text(encoding="utf-8")

    assert "Refusing legacy observer deployment" in deploy
    assert "exit 64" in deploy
    assert "systemctl" not in deploy
    assert "pinctrl" not in deploy
