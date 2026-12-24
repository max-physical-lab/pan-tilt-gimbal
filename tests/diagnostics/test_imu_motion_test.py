from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import re
import sys
import time

import pytest

_DIAGNOSTICS_PATH = Path(__file__).parents[2] / "tools" / "diagnostics"
_TOOLS_PATH = Path(__file__).parents[2] / "tools"
sys.path.insert(0, str(_DIAGNOSTICS_PATH))
sys.path.insert(0, str(_TOOLS_PATH / "src"))

_MODULE_PATH = _DIAGNOSTICS_PATH / "imu_motion_test.py"
_SPEC = importlib.util.spec_from_file_location("gimbal_imu_motion_test", _MODULE_PATH)
assert _SPEC is not None and _SPEC.loader is not None
_MODULE = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = _MODULE
_SPEC.loader.exec_module(_MODULE)

# Import directly from the imu_motion package (which is now in tools/diagnostics)
from imu_motion.definitions import Sample  # noqa: E402
from imu_motion.motion_analysis import (  # noqa: E402
    YawIntegrator,
    estimate_stationary,
    near_zero_speed,
    decode_sensor_bytes,
    classify_motion_evidence,
    vector_angle_degrees,
)
from imu_motion import gimbal_api  # noqa: E402
from imu_motion.gimbal_api import GimbalApi  # noqa: E402
from imu_motion.readiness_checks import stop_readbacks_confirmed  # noqa: E402
from imu_motion.steady_speed_test import periodic_rate_summary  # noqa: E402


def test_decode_sensor_bytes_uses_signed_little_endian_words() -> None:
    sample = decode_sensor_bytes(
        "0x64 0x00 0x9c 0xff 0x00 0x80 0x00 0x40 0x00 0xc0 0x10 0x00",
        1.0,
    )

    assert sample.gyro_dps == pytest.approx((100 * 0.00875, -100 * 0.00875, -32768 * 0.00875))
    assert sample.accel_g == pytest.approx((16384 * 0.000061, -16384 * 0.000061, 16 * 0.000061))


def test_decode_rejects_truncated_or_malformed_sensor_reads() -> None:
    with pytest.raises(ValueError, match="expected 12 IMU bytes"):
        decode_sensor_bytes("0x00 0x01", 1.0)


def test_stationary_calibration_extracts_bias_and_gravity_direction() -> None:
    samples = [
        Sample(float(i) / 100, (1.0 + i % 2 * 0.01, -2.0, 0.5), (0.01, -0.99, 0.02))
        for i in range(100)
    ]

    bias, axis = estimate_stationary(samples)

    assert bias == pytest.approx((1.005, -2.0, 0.5))
    assert axis == pytest.approx((0.010096, -0.999746, 0.020192), abs=1e-5)


def test_stationary_calibration_rejects_non_gravity_magnitude() -> None:
    samples = [Sample(float(i), (0.0, 0.0, 0.0), (0.0, 0.0, 0.2)) for i in range(40)]

    with pytest.raises(ValueError, match="gravity magnitude"):
        estimate_stationary(samples)


def test_yaw_integrator_removes_bias_and_integrates_about_gravity_axis() -> None:
    integrator = YawIntegrator((1.0, 2.0, 3.0), (0.0, 1.0, 0.0))
    assert integrator.add(Sample(0.0, (1.0, 12.0, 3.0), (0.0, 1.0, 0.0))) == pytest.approx(10.0)
    assert integrator.add(Sample(0.1, (1.0, 12.0, 3.0), (0.0, 1.0, 0.0))) == pytest.approx(10.0)
    assert integrator.angle_deg == pytest.approx(1.0)


def test_yaw_integrator_rejects_long_sensor_gap_and_implausible_rate() -> None:
    integrator = YawIntegrator((0.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    integrator.add(Sample(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)))
    with pytest.raises(TimeoutError, match="sample gap"):
        integrator.add(Sample(0.3, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)))

    saturated = YawIntegrator((0.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    with pytest.raises(RuntimeError, match="saturated"):
        saturated.add(Sample(0.0, (0.0, 0.0, 300.0), (0.0, 0.0, 1.0)))


def test_periodic_rate_summary_finds_a_known_oscillation_after_detrending() -> None:
    import math

    samples = [
        (index / 52.0, 4.0 + 0.3 * (index / 52.0) + 2.5 * math.sin(2 * math.pi * 2.0 * index / 52.0))
        for index in range(260)
    ]

    summary = periodic_rate_summary(samples)

    assert summary["state"] == "ok"
    assert summary["dominant_frequency_hz"] == pytest.approx(2.0, abs=0.11)
    assert summary["dominant_component_amplitude_dps"] == pytest.approx(2.5, abs=0.15)


def test_periodic_rate_summary_rejects_short_capture() -> None:
    assert periodic_rate_summary([(0.0, 0.0)] * 20) == {
        "sample_count": 20,
        "state": "insufficient_samples",
    }


def test_speed_heartbeat_is_explicitly_a_no_can_renewal(monkeypatch) -> None:
    api = GimbalApi("http://example.invalid")
    calls = []

    def fake_request(path, payload=None):
        calls.append((path, payload))
        return {"status": "renewed", "can_command_sent": False}

    monkeypatch.setattr(api, "_request", fake_request)

    result = api.heartbeat(5, 12)

    assert result["status"] == "renewed"
    assert calls == [(
        "/api/motor/speed/heartbeat",
        {"node_id": 1, "speed_rpm": 5, "lease_generation": 12},
    )]


def test_speed_heartbeat_rejects_unexpected_can_resend(monkeypatch) -> None:
    api = GimbalApi("http://example.invalid")
    monkeypatch.setattr(
        api,
        "_request",
        lambda *_args, **_kwargs: {"status": "renewed", "can_command_sent": True},
    )

    with pytest.raises(RuntimeError, match="no-CAN renewal"):
        api.heartbeat(5, 12)


def test_motion_test_mutations_use_live_owner_epoch_and_server_time(monkeypatch) -> None:
    api = GimbalApi("http://example.invalid")
    requests = []

    class FakeResponse:
        headers = {"X-Response-Age-Seconds": "0.900"}

        def __init__(self, payload):
            self.payload = payload

        def __enter__(self):
            return self

        def __exit__(self, *_args):
            return False

        def read(self):
            return json.dumps(self.payload).encode()

    def fake_urlopen(request, timeout):
        requests.append(request)
        if request.full_url.endswith("/api/status"):
            return FakeResponse({
                "gimbal": {
                    "control_owner_instance_id": "a" * 32,
                    "control_owner_time_unix_ms": time.time_ns() // 1_000_000,
                    "safety": {"axes": {"1": {"operator_claim": "someone-else"}}},
                }
            })
        return FakeResponse({"status": "ok", "verification": "verified", "operator_claim": "mine"})

    monkeypatch.setattr(gimbal_api, "urlopen", fake_urlopen)

    assert api.speed(125)["status"] == "ok"

    assert [request.full_url for request in requests] == [
        "http://example.invalid/api/status",
        "http://example.invalid/api/motor/speed/claim",
        "http://example.invalid/api/motor/speed",
    ]
    assert json.loads(requests[1].data)["replaces"] == "someone-else"
    assert json.loads(requests[2].data)["operator_claim"] == "mine"
    key = requests[1].get_header("Idempotency-key")
    assert key is not None
    assert re.fullmatch(r"[a-f0-9]{32}\.[0-9a-z]{8,12}\.[a-f0-9]{32}", key)
    assert int(key.split(".")[1], 36) - time.time() * 1000 > 500, "the page's clock was read 0.9 s before it was served"


def test_one_rpm_signed_encoder_readback_counts_as_near_zero_only_with_encoder_quiet_check() -> None:
    assert near_zero_speed(0)
    assert near_zero_speed(1)
    assert near_zero_speed(-1)
    assert not near_zero_speed(2)
    assert not near_zero_speed(None)


def test_stop_confirmation_accepts_deceleration_readback_lag_only_when_encoder_is_stable() -> None:
    assert stop_readbacks_confirmed([
        {"rpm": -3, "encoder_counts": -100},
        {"rpm": 0, "encoder_counts": -100},
    ])
    assert not stop_readbacks_confirmed([
        {"rpm": -3, "encoder_counts": -100},
        {"rpm": 0, "encoder_counts": -110},
    ])
    assert not stop_readbacks_confirmed([
        {"rpm": -4, "encoder_counts": -100},
        {"rpm": 0, "encoder_counts": -100},
    ])
    assert not stop_readbacks_confirmed([
        {"rpm": -1, "encoder_counts": -100},
        {"rpm": -2, "encoder_counts": -100},
    ])


def test_motion_classifier_separates_encoder_and_imu_evidence_without_claiming_cause() -> None:
    assert classify_motion_evidence(
        encoder_span_counts=20,
        encoder_motion_threshold_counts=3,
        imu_baseline_valid=True,
        gyro_change_peak_dps=4.0,
        gravity_direction_change_deg=5.0,
        accel_magnitude_deviation_g=0.2,
    ) == "encoder_and_imu_activity"
    assert classify_motion_evidence(
        encoder_span_counts=0,
        encoder_motion_threshold_counts=3,
        imu_baseline_valid=True,
        gyro_change_peak_dps=4.0,
        gravity_direction_change_deg=0.0,
        accel_magnitude_deviation_g=0.0,
    ) == "imu_activity_without_encoder_change"
    assert classify_motion_evidence(
        encoder_span_counts=20,
        encoder_motion_threshold_counts=3,
        imu_baseline_valid=True,
        gyro_change_peak_dps=0.0,
        gravity_direction_change_deg=0.0,
        accel_magnitude_deviation_g=0.0,
    ) == "encoder_activity_only"


def test_motion_classifier_fails_closed_when_imu_baseline_is_not_valid() -> None:
    assert classify_motion_evidence(
        encoder_span_counts=0,
        encoder_motion_threshold_counts=3,
        imu_baseline_valid=False,
        gyro_change_peak_dps=10.0,
        gravity_direction_change_deg=10.0,
        accel_magnitude_deviation_g=0.5,
    ) == "imu_baseline_unreliable"
    assert classify_motion_evidence(
        encoder_span_counts=20,
        encoder_motion_threshold_counts=3,
        imu_baseline_valid=False,
        gyro_change_peak_dps=None,
        gravity_direction_change_deg=None,
        accel_magnitude_deviation_g=None,
    ) == "encoder_activity_imu_unreliable"


def test_motion_classifier_labels_no_signal_only_for_the_capture_window() -> None:
    assert classify_motion_evidence(
        encoder_span_counts=0,
        encoder_motion_threshold_counts=3,
        imu_baseline_valid=True,
        gyro_change_peak_dps=0.0,
        gravity_direction_change_deg=0.0,
        accel_magnitude_deviation_g=0.0,
    ) == "no_motion_signal_during_capture"


def test_accelerometer_gravity_direction_reports_tilt_not_absolute_yaw() -> None:
    assert vector_angle_degrees((0.0, 0.0, 1.0), (0.0, 1.0, 0.0)) == pytest.approx(90.0)
    assert vector_angle_degrees((0.0, 0.0, 1.0), (0.0, 0.0, 1.0)) == pytest.approx(0.0)
    assert vector_angle_degrees((0.0, 0.0, 0.0), (0.0, 0.0, 1.0)) is None
