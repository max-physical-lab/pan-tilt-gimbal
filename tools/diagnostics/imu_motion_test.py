#!/usr/bin/env python3
"""Pan-axis diagnostics using the LSM6DS3.

The normal test path is operator-run and guarded: it controls only CAN ID 1,
never toggles GPIO17/CAN enable, and sends a CAN zero-speed command on exit.
``--observe-only`` temporarily configures the IMU and compares it with encoder
readbacks, but sends no motor command. IMU yaw is relative gyro integration,
not an absolute heading measurement.
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))


from imu_motion.definitions import MAX_ALLOWED_ANGLE_DEG, NODE_ID, STEADY_TEST_MAX_TRAVEL_DEG, Sample  # noqa: E402
from imu_motion.gimbal_api import GimbalApi  # noqa: E402
from imu_motion.motion_analysis import YawIntegrator, estimate_stationary, near_zero_speed  # noqa: E402
from imu_motion.motion_execution import command_speed, confirm_stopped, move_to  # noqa: E402
from imu_motion.observer import observe_only  # noqa: E402
from imu_motion.readiness_checks import preflight, verify_quiescent  # noqa: E402
from imu_motion.sensor_io import ImuStream  # noqa: E402
from imu_motion.steady_speed_test import steady_speed_test  # noqa: E402


def collect(integrator: YawIntegrator, stream: ImuStream, duration: float) -> list[float]:
    end = time.monotonic() + duration
    collected: list[float] = []
    while time.monotonic() < end:
        sample = stream.read()
        collected.append(integrator.add(sample))
    return collected


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--api", default="http://100.99.30.38:8765")
    parser.add_argument("--ssh-host", default="chenliangyu@100.99.30.38")
    parser.add_argument("--rpm", type=int, default=5, help="low-speed test command; defaults to 5 RPM")
    parser.add_argument("--target-deg", type=float, default=30.0, help="relative sweep target; defaults to +/-30 degrees")
    parser.add_argument("--single-pulse-rpm", type=int, help="send one signed low-speed command, then stop (no heartbeat refresh)")
    parser.add_argument("--single-pulse-seconds", type=float, help="duration for --single-pulse-rpm; limited to 0.75 seconds")
    parser.add_argument("--steady-speed-rpm", type=int, help="hold one verified F6 target, renewing lease without resending CAN")
    parser.add_argument("--steady-seconds", type=float, help="steady capture duration; limited by the platform travel guard")
    parser.add_argument("--calibrate-only", action="store_true", help="check IMU and CAN readiness without moving the platform")
    parser.add_argument("--observe-only", action="store_true", help="compare temporary IMU readings with the Pan encoder; sends no motor commands")
    parser.add_argument("--observe-seconds", type=float, default=15.0, help="observation window for --observe-only (5..45 seconds)")
    args = parser.parse_args()
    if not 1 <= args.rpm <= 20:
        parser.error("--rpm must be between 1 and 20 for this guarded test")
    if not 5 <= args.target_deg <= 70:
        parser.error("--target-deg must be between 5 and 70, inside the 85-degree hard guard")
    if (args.single_pulse_rpm is None) != (args.single_pulse_seconds is None):
        parser.error("--single-pulse-rpm and --single-pulse-seconds must be provided together")
    if args.single_pulse_rpm is not None and (not 1 <= abs(args.single_pulse_rpm) <= 5 or not 0 < args.single_pulse_seconds <= 0.75):
        parser.error("single-pulse test is limited to 1..5 RPM and 0..0.75 seconds")
    if (args.steady_speed_rpm is None) != (args.steady_seconds is None):
        parser.error("--steady-speed-rpm and --steady-seconds must be provided together")
    if args.steady_speed_rpm is not None:
        if not 1 <= abs(args.steady_speed_rpm) <= 30 or not 1.0 <= args.steady_seconds <= 8.0:
            parser.error("steady tests are limited to 1..30 RPM and 1..8 seconds")
        if abs(args.steady_speed_rpm) * (args.steady_seconds + 1.0) + 5.0 > STEADY_TEST_MAX_TRAVEL_DEG:
            parser.error("steady test exceeds the 60-degree travel budget including stop reserve")
    if args.steady_speed_rpm is not None and args.single_pulse_rpm is not None:
        parser.error("steady-speed and single-pulse modes are mutually exclusive")
    if not 5.0 <= args.observe_seconds <= 45.0:
        parser.error("--observe-seconds must be between 5 and 45 seconds")

    api = GimbalApi(args.api)
    if args.observe_only:
        try:
            return observe_only(api, args.ssh_host, args.observe_seconds)
        except Exception as exc:  # noqa: BLE001
            print(json.dumps({"event": "observation_failed", "error": str(exc), "motor_commands": "none", "gpio17": "untouched"}, ensure_ascii=False), file=sys.stderr, flush=True)
            return 2
    gimbal, sequence = preflight(api)
    print(json.dumps({
        "event": "preflight_passed",
        "pan_encoder_deg_motor_shaft": gimbal["axes"][0].get("encoder_cumulative_degrees"),
        "pan_can_enabled": True,
        "gpio17": "left unchanged",
        "motor2": "untouched",
        "command_sequence": sequence,
        "rpm_limit": args.rpm,
        "angle_limit_deg": MAX_ALLOWED_ANGLE_DEG,
    }, ensure_ascii=False), flush=True)
    try:
        verify_quiescent(api, gimbal, sequence)
    except Exception as exc:  # noqa: BLE001
        print(json.dumps({"event": "test_aborted", "error": str(exc), "motion": "not started"}, ensure_ascii=False), file=sys.stderr, flush=True)
        return 2

    stream: ImuStream | None = None
    motion_may_be_active = False
    zero_verified = False
    try:
        stream = ImuStream(args.ssh_host)
        calibration: list[Sample] = []
        while len(calibration) < 120:
            calibration.append(stream.read(timeout=1.0))
        bias, gravity_axis = estimate_stationary(calibration)
        integrator = YawIntegrator(bias, gravity_axis)
        quiet = collect(integrator, stream, 0.5)
        quiet_peak = max((abs(rate) for rate in quiet), default=0.0)
        if abs(integrator.angle_deg) > 2.0 or quiet_peak > 8.0:
            raise RuntimeError(f"IMU baseline unstable; no movement attempted (drift={integrator.angle_deg:.2f}°, peak={quiet_peak:.2f}°/s)")
        print(json.dumps({
            "event": "imu_calibrated",
            "samples": len(calibration),
            "gyro_bias_dps": [round(value, 3) for value in bias],
            "gravity_axis": [round(value, 4) for value in gravity_axis],
            "quiet_drift_deg": round(integrator.angle_deg, 3),
            "quiet_peak_yaw_rate_dps": round(quiet_peak, 3),
        }, ensure_ascii=False), flush=True)
        if args.calibrate_only:
            print(json.dumps({"event": "calibration_complete", "motion": "not requested"}, ensure_ascii=False), flush=True)
            return 0

        if args.steady_speed_rpm is not None:
            motion_may_be_active = True
            summary, sequence = steady_speed_test(
                api,
                stream,
                integrator,
                args.steady_speed_rpm,
                args.steady_seconds,
                sequence,
            )
            motion_may_be_active = False
            print(json.dumps(summary, ensure_ascii=False), flush=True)
            return 0

        if args.single_pulse_rpm is not None:
            motion_may_be_active = True
            response, sequence = command_speed(api, args.single_pulse_rpm, sequence)
            rates = collect(integrator, stream, args.single_pulse_seconds)
            if abs(integrator.angle_deg) >= MAX_ALLOWED_ANGLE_DEG:
                raise RuntimeError(f"85-degree hard guard reached at {integrator.angle_deg:.2f} degrees")
            stop, sequence = command_speed(api, 0, sequence)
            stop_confirmation = confirm_stopped(api, stream, integrator, timeout=6.0)
            zero_verified = bool(stop_confirmation["confirmed"])
            motion_may_be_active = not zero_verified
            if not zero_verified:
                raise RuntimeError(f"single-pulse stop or IMU continuity not confirmed: {stop_confirmation}")
            motion_may_be_active = False
            final = api.status()
            axis = next(axis for axis in final["axes"] if axis.get("node_id") == NODE_ID)
            print(json.dumps({
                "event": "single_pulse_complete",
                "command_rpm": args.single_pulse_rpm,
                "duration_s": args.single_pulse_seconds,
                "relative_yaw_deg": round(integrator.angle_deg, 3),
                "yaw_rate_mean_dps": round(statistics.fmean(rates), 3) if rates else None,
                "yaw_rate_sigma_dps": round(statistics.pstdev(rates), 3) if len(rates) > 1 else None,
                "yaw_rate_range_dps": round(max(rates) - min(rates), 3) if rates else None,
                "max_sample_gap_s": round(integrator.max_gap_seconds, 4),
                "start_command_rtt_ms": response.get("measured_elapsed_ms"),
                "stop_speed_readback_rpm": stop.get("speed_readback_rpm"),
                "stop_confirmation": stop_confirmation,
                "pan_speed_rpm": axis.get("speed_rpm"),
                "motor_power_unchanged": final.get("motor_power", {}).get("enabled") is True,
                "motor2": "untouched",
            }, ensure_ascii=False), flush=True)
            return 0

        # A short, bounded positive pulse reveals how the motor direction maps
        # onto actual platform yaw; it is stopped before the guarded sweep.
        motion_may_be_active = True
        response, sequence = command_speed(api, args.rpm, sequence)
        pilot_rates = collect(integrator, stream, 0.25)
        pilot_delta = integrator.angle_deg
        print(json.dumps({
            "event": "direction_pulse_observed",
            "command_rpm": args.rpm,
            "actual_yaw_deg": round(pilot_delta, 3),
            "yaw_rate_mean_dps": round(statistics.fmean(pilot_rates), 3),
            "speed_readback_rpm": response.get("speed_readback_rpm"),
        }, ensure_ascii=False), flush=True)
        stop, sequence = command_speed(api, 0, sequence)
        stop_confirmation = confirm_stopped(api, stream, integrator)
        zero_verified = bool(stop_confirmation["confirmed"])
        motion_may_be_active = not zero_verified
        if not zero_verified:
            raise RuntimeError(f"pilot stop or IMU continuity not confirmed: {stop_confirmation}")
        if abs(pilot_delta) < 0.5:
            raise RuntimeError(f"Pan motor/IMU direction cannot be resolved safely: 0.25s at {args.rpm} RPM produced {pilot_delta:.3f}°; stopped")
        motor_sign_for_positive_yaw = 1 if pilot_delta > 0 else -1
        print(json.dumps({
            "event": "direction_pulse_stopped",
            "command_rpm": args.rpm,
            "actual_yaw_deg": round(pilot_delta, 3),
            "yaw_rate_mean_dps": round(statistics.fmean(pilot_rates), 3),
            "speed_readback_rpm": response.get("speed_readback_rpm"),
            "stop_verified": zero_verified,
            "stop_speed_readback_rpm": stop.get("speed_readback_rpm"),
            "stop_confirmation": stop_confirmation,
            "motor_sign_for_positive_yaw": motor_sign_for_positive_yaw,
        }, ensure_ascii=False), flush=True)

        motion_may_be_active = True
        sequence, _, _ = move_to(api, stream, integrator, args.target_deg, motor_sign_for_positive_yaw, args.rpm, sequence)
        motion_may_be_active = False
        motion_may_be_active = True
        sequence, _, _ = move_to(api, stream, integrator, -args.target_deg, motor_sign_for_positive_yaw, args.rpm, sequence)
        motion_may_be_active = False
        motion_may_be_active = True
        sequence, _, _ = move_to(api, stream, integrator, 0.0, motor_sign_for_positive_yaw, args.rpm, sequence)
        motion_may_be_active = False
        final = api.status()
        axis = next(axis for axis in final["axes"] if axis.get("node_id") == NODE_ID)
        if not near_zero_speed(axis.get("speed_rpm")):
            raise RuntimeError(f"final Pan stop not reflected in status: {axis}")
        print(json.dumps({
            "event": "test_complete",
            "final_relative_yaw_deg": round(integrator.angle_deg, 3),
            "pan_speed_rpm": axis.get("speed_rpm"),
            "pan_encoder_cumulative_degrees_motor_shaft": axis.get("encoder_cumulative_degrees"),
            "pan_encoder_delta_degrees_motor_shaft": round(
                (axis["encoder_cumulative_counts"] - next(item for item in gimbal["axes"] if item.get("node_id") == NODE_ID)["encoder_cumulative_counts"])
                * 360.0 / 16384.0,
                3,
            ),
            "gpio17": final.get("motor_power"),
        }, ensure_ascii=False), flush=True)
        return 0
    except BaseException as exc:
        if motion_may_be_active:
            try:
                stop = api.speed(0)
                stop_confirmation = confirm_stopped(api, stream, integrator) if stream is not None and "integrator" in locals() else {"confirmed": False}
                zero_verified = bool(stop_confirmation["confirmed"])
                motion_may_be_active = False  # stop command accepted; never restart motion on exit
                print(json.dumps({"event": "emergency_stop_confirmation", "speed_readback_rpm": stop.get("speed_readback_rpm"), **stop_confirmation}, ensure_ascii=False), flush=True)
            except Exception as stop_error:  # noqa: BLE001
                print(f"STOP COMMAND FAILED (GPIO17 intentionally left on): {stop_error}", file=sys.stderr, flush=True)
        print(json.dumps({"event": "test_aborted", "error": str(exc), "zero_verified": zero_verified, "yaw_deg": round(integrator.angle_deg, 3) if "integrator" in locals() else None}, ensure_ascii=False), file=sys.stderr, flush=True)
        return 2
    finally:
        if motion_may_be_active:
            try:
                api.speed(0)
            except Exception as stop_error:  # noqa: BLE001
                print(f"FINAL STOP COMMAND FAILED (GPIO17 intentionally left on): {stop_error}", file=sys.stderr, flush=True)
        if stream is not None:
            try:
                stream.close()
            except Exception as restore_error:  # noqa: BLE001
                print(f"IMU register restore failed: {restore_error}", file=sys.stderr, flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
