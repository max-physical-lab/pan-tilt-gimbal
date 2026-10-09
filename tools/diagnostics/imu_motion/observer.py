"""IMU observation mode: passive monitoring without motor commands."""

from __future__ import annotations

import json
import time
from typing import Any

from imu_motion.definitions import (
    ENCODER_MOTION_THRESHOLD_COUNTS,
    IMU_GRAVITY_DIRECTION_THRESHOLD_DEG,
    NODE_ID,
    SAMPLE_GAP_LIMIT_SECONDS,
    Sample,
)
from imu_motion.gimbal_api import GimbalApi
from imu_motion.motion_analysis import (
    YawIntegrator,
    classify_motion_evidence,
    estimate_stationary,
    mean_vector,
    near_zero_speed,
    vector_angle_degrees,
    vector_magnitude,
)
from imu_motion.sensor_io import ImuStream


def observe_only(api: GimbalApi, host: str, duration: float) -> int:
    """Temporarily sample the IMU and encoder without sending motor commands."""
    initial = api.status()
    initial_axes = {axis.get("node_id"): axis for axis in initial.get("axes", [])}
    initial_pan = initial_axes.get(NODE_ID, {})
    initial_count = initial_pan.get("encoder_cumulative_counts")
    initial_speed = initial_pan.get("speed_rpm")
    initial_lease = initial.get("safety", {}).get("axes", {}).get("1", {}).get("active")
    print(json.dumps({
        "event": "observation_started",
        "mode": "read_only_no_motor_commands",
        "duration_seconds": duration,
        "gpio17": "untouched",
        "motor_commands": "none",
        "pan_initial_encoder_counts": initial_count,
        "pan_initial_speed_rpm": initial_speed,
        "pan_initial_lease_active": initial_lease,
    }, ensure_ascii=False), flush=True)

    stream = ImuStream(host)
    sensor_config_restored = False
    try:
        baseline: list[Sample] = []
        while len(baseline) < 120:
            baseline.append(stream.read(timeout=1.0))

        bias: tuple[float, ...] | None = None
        gravity_axis: tuple[float, ...] | None = None
        baseline_error: str | None = None
        try:
            bias, gravity_axis = estimate_stationary(baseline)
        except ValueError as exc:
            baseline_error = str(exc)

        baseline_gimbal = api.status()
        baseline_pan = next(
            (axis for axis in baseline_gimbal.get("axes", []) if axis.get("node_id") == NODE_ID),
            {},
        )
        baseline_count = baseline_pan.get("encoder_cumulative_counts")
        baseline_age = baseline_gimbal.get("status_age_seconds")
        initial_stopped = (
            near_zero_speed(initial_speed)
            and initial_lease is False
            and isinstance(initial_count, int)
            and isinstance(baseline_count, int)
            and abs(baseline_count - initial_count) <= ENCODER_MOTION_THRESHOLD_COUNTS
            and baseline_pan.get("online") is True
            and isinstance(baseline_age, (int, float))
            and baseline_age <= 1.2
        )
        baseline_gravity_delta = vector_angle_degrees(
            mean_vector([sample.accel_g for sample in baseline[:40]]),
            mean_vector([sample.accel_g for sample in baseline[-40:]]),
        )
        baseline_valid = (
            bias is not None
            and initial_stopped
            and baseline_gravity_delta is not None
            and baseline_gravity_delta <= IMU_GRAVITY_DIRECTION_THRESHOLD_DEG
        )

        integrator = YawIntegrator(bias, gravity_axis) if baseline_valid and bias is not None and gravity_axis is not None else None
        observed: list[Sample] = []
        encoder_samples: list[dict[str, Any]] = []
        if isinstance(initial_count, int):
            encoder_samples.append({"count": initial_count, "speed_rpm": initial_speed})
        if isinstance(baseline_count, int) and baseline_pan.get("online") is True and isinstance(baseline_age, (int, float)) and baseline_age <= 1.2:
            encoder_samples.append({"count": baseline_count, "speed_rpm": baseline_pan.get("speed_rpm")})

        start = time.monotonic()
        end = start + duration
        next_status = start
        integrator_error: str | None = None
        while time.monotonic() < end:
            sample = stream.read(timeout=min(SAMPLE_GAP_LIMIT_SECONDS, max(0.05, end - time.monotonic())))
            observed.append(sample)
            if integrator is not None and integrator_error is None:
                try:
                    integrator.add(sample)
                except (RuntimeError, TimeoutError) as exc:
                    integrator_error = str(exc)
            if time.monotonic() >= next_status:
                gimbal = api.status()
                age = gimbal.get("status_age_seconds")
                axis = next(
                    (item for item in gimbal.get("axes", []) if item.get("node_id") == NODE_ID),
                    {},
                )
                count = axis.get("encoder_cumulative_counts")
                if axis.get("online") is True and isinstance(count, int) and isinstance(age, (int, float)) and age <= 1.2:
                    encoder_samples.append({"count": count, "speed_rpm": axis.get("speed_rpm")})
                next_status = time.monotonic() + 0.7

        final_gimbal = api.status()
        final_pan = next(
            (axis for axis in final_gimbal.get("axes", []) if axis.get("node_id") == NODE_ID),
            {},
        )
        final_count = final_pan.get("encoder_cumulative_counts")
        final_age = final_gimbal.get("status_age_seconds")
        if final_pan.get("online") is True and isinstance(final_count, int) and isinstance(final_age, (int, float)) and final_age <= 1.2:
            encoder_samples.append({"count": final_count, "speed_rpm": final_pan.get("speed_rpm")})

        counts = [item["count"] for item in encoder_samples if isinstance(item.get("count"), int)]
        encoder_span = max(counts) - min(counts) if counts else None
        encoder_motion = encoder_span is not None and encoder_span > ENCODER_MOTION_THRESHOLD_COUNTS
        baseline_gyro = mean_vector([sample.gyro_dps for sample in baseline])
        final_gyro = mean_vector([sample.gyro_dps for sample in observed[-min(40, len(observed)):]])
        gyro_change_peak = None
        gyro_mean_shift = vector_magnitude(
            tuple(final_gyro[i] - baseline_gyro[i] for i in range(3))
            if final_gyro is not None and baseline_gyro is not None
            else None
        )
        if baseline_gyro is not None and observed:
            gyro_change_peak = max(
                vector_magnitude(tuple(sample.gyro_dps[i] - baseline_gyro[i] for i in range(3))) or 0.0
                for sample in observed
            )
        gravity_change = vector_angle_degrees(
            mean_vector([sample.accel_g for sample in baseline[-40:]]),
            mean_vector([sample.accel_g for sample in observed[-min(40, len(observed)):]]),
        )
        baseline_accel_magnitude = vector_magnitude(mean_vector([sample.accel_g for sample in baseline]))
        accel_deviation = None
        if baseline_accel_magnitude is not None and observed:
            accel_deviation = max(
                abs((vector_magnitude(sample.accel_g) or 0.0) - baseline_accel_magnitude)
                for sample in observed
            )
        raw_gyro_peak = max((vector_magnitude(sample.gyro_dps) or 0.0 for sample in observed), default=None)
        relative_yaw = integrator.angle_deg if integrator is not None else None

        # A non-zero gyro baseline is exposed, never silently called motion or
        # drift: a constant yaw rate and a gyro zero-rate offset are not
        # separable from a single capture without an independent yaw reference.
        classification = classify_motion_evidence(
            encoder_span_counts=encoder_span,
            encoder_motion_threshold_counts=ENCODER_MOTION_THRESHOLD_COUNTS,
            imu_baseline_valid=baseline_valid and integrator_error is None,
            gyro_change_peak_dps=gyro_change_peak,
            gravity_direction_change_deg=gravity_change,
            accel_magnitude_deviation_g=accel_deviation,
        )
        stream.close()
        sensor_config_restored = True
        print(json.dumps({
            "event": "observation_complete",
            "sensor": "LSM6DS3_WHO_AM_I_0x69",
            "sensor_config_restored_on_exit": sensor_config_restored,
            "motor_commands": "none",
            "gpio17": "untouched",
            "samples": {"baseline": len(baseline), "observed": len(observed)},
            "baseline_valid_for_relative_comparison": baseline_valid and integrator_error is None,
            "baseline_error": baseline_error,
            "baseline_pan_stopped_and_encoder_stable": initial_stopped,
            "baseline_gravity_direction_change_deg": round(baseline_gravity_delta, 3) if baseline_gravity_delta is not None else None,
            "gyro_mean_baseline_dps": [round(value, 3) for value in baseline_gyro] if baseline_gyro is not None else None,
            "gyro_mean_shift_dps": round(gyro_mean_shift, 3) if gyro_mean_shift is not None else None,
            "gyro_peak_change_from_baseline_dps": round(gyro_change_peak, 3) if gyro_change_peak is not None else None,
            "gyro_raw_peak_magnitude_dps": round(raw_gyro_peak, 3) if raw_gyro_peak is not None else None,
            "relative_gyro_integral_yaw_deg_not_absolute": round(relative_yaw, 3) if relative_yaw is not None else None,
            "gravity_direction_change_deg_tilt_only_not_yaw": round(gravity_change, 3) if gravity_change is not None else None,
            "accel_magnitude_max_deviation_g": round(accel_deviation, 4) if accel_deviation is not None else None,
            "pan_encoder_samples": encoder_samples,
            "pan_encoder_span_counts": encoder_span,
            "pan_encoder_span_motor_shaft_degrees": round(encoder_span * 360.0 / 16384.0, 3) if encoder_span is not None else None,
            "pan_encoder_motion_observed": encoder_motion if encoder_span is not None else None,
            "classification": classification,
            "imu_stream_error": integrator_error,
            "limits": [
                "only this capture window is assessed; it cannot reconstruct an earlier unlogged event",
                "a constant yaw rate and gyro zero-rate offset are ambiguous without independent yaw reference",
                "encoder movement does not prove whether it was human, motor, or coupling motion",
            ],
        }, ensure_ascii=False), flush=True)
        return 0
    finally:
        if not sensor_config_restored:
            stream.close()
