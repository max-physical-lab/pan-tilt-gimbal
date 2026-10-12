"""Configuration constants and release metadata for control runtime."""

from __future__ import annotations

from pathlib import Path

import gimbal_camera_host


AXES = {
    1: {"node_id": 1, "name": "Pan / 水平"},
    2: {"node_id": 2, "name": "Tilt / 垂直"},
}
CONTROL_MUTATION_PATH_PREFIXES = (
    "/api/motor/",
    "/api/motion/",
    "/api/experiment/",
)
CONTROL_MUTATION_PATHS = frozenset({"/api/power/motor"})

# Both installed SERVO42D axes are configured in SR_CLOSE, whose documented
# command ceiling is 1500 RPM. Keep the API and panel within that active mode.
# Non-zero motion still requires explicit motor power + CAN enable.
# This is the drive command ceiling, not a claim that the attached mechanics
# or load have been validated at this speed.
MAX_SPEED_RPM = 1500
SPEED_ACCELERATION = 64
POWER_CUT_CAN_TIMEOUT = 0.25
POWER_CUT_IO_LOCK_TIMEOUT = 0.5
CAN_STATUS_TIMEOUT = 0.25
CAN_COMMAND_TIMEOUT = 0.45
# High-rate F5 traffic can delay a 0x31 reply during endpoint confirmation.
# Allow two retries after the first timed-out request, but still fault closed
# unless one of the three reads returns a fresh encoder coordinate.
POSITION_ENCODER_TIMEOUT_RETRIES = 2
# After the trajectory the held F5 target is already delivered, so a drive that stays silent
# for a few reads is not a reason to fault (a fault needs a motor power cycle to clear).
# Keep retrying the endpoint readback for this long before failing closed.
POSITION_SETTLE_FEEDBACK_GRACE_SECONDS = 3.0
POSITION_SPEED_FEEDBACK_INTERVAL_SECONDS = 0.1
POSITION_SPEED_FEEDBACK_TIMEOUT_SECONDS = 0.25
ENCODER_FEEDBACK_POLL_INTERVAL_SECONDS = 0.02
MOTOR_POWER_OBSERVATION_INTERVAL_SECONDS = 0.05
MOTION_POWER_OBSERVATION_MAX_AGE_SECONDS = 0.15
SPEED_LEASE_SECONDS = 1.5
SPEED_WATCHDOG_INTERVAL = 0.2
MOTION_TRACE_SAMPLE_INTERVAL = 0.2
POSITION_CONTROL_SPIN_WINDOW_SECONDS = 0.00025
# "0" keeps every F5 write in this process (the pre-pacer write-first loop).
F5_PACER_ENV = "GIMBAL_F5_PACER"


MOTION_TRACE_STOP_TAIL_SECONDS = 2.5
MOTION_TRACE_READ_ERROR_BACKOFF_SECONDS = 1.0
MOTION_TRACE_MAX_SAMPLES = 16384
# A status sweep is a best-effort observation, not proof that a motor stopped
# responding. Require several consecutive full-sweep misses before the status
# watchdog even considers a recovery action.
STATUS_FAILSAFE_STREAK = 5
CAN_RECOVERY_FAILURES = 3
# After a recycle that could not confirm the drive's 0x01 disable, wait before trying again.
CAN_RECYCLE_RETRY_BACKOFF_SECONDS = 10.0
# While a trajectory runs, an enabled encoder auto-return stream that delivers nothing for this long means the receive
# path is dead (healthy runs never pause beyond ~30 ms). 2026-10-12: the bus died 1.25 s into a path and nothing noticed
# until the path ended.
CAN_RX_SILENCE_SECONDS = 0.25
# The servo's 0x35 frames and the Pi's F5 frames share one CAN ID (the node address). Two talkers that start on the same ID in
# the same bit time corrupt each other's data field; at a free-running 2 ms period against 500 Hz F5 the adapter lost the bus
# (2026-10-12). Below this period the runtime does not enable auto-return.
ENCODER_AUTO_RETURN_MIN_PERIOD_MS = 4
# Slot polling (path field ``encoder_poll_hz``): the host asks for the encoder with the F5 frames, so the servos never talk
# unasked. Measured soft-poll round trips (2026-10-12): p50 ~1.4 ms, p99 ~6 ms, so against 2 ms slots (500 Hz) a reply can
# land after the next F5; one poll per 2-4 slots is the realistic ceiling there. Below 50 Hz the polling gains nothing over
# the 20 ms timer poll it replaces.
ENCODER_POLL_MIN_HZ = 50
CAN_RX_CHECK_INTERVAL_SECONDS = 0.02
# A forced recycle needs no drive acknowledgement, so drives that stay silent (unpowered, unwired) would
# trigger one every few seconds: each further forced recycle waits twice as long, up to this.
CAN_RECYCLE_BACKOFF_MAX_SECONDS = 120.0
STATUS_LOCK_WAIT = 0.01
# F6 is intentionally one-way. A separate 0x32 readback verifies the latest
# value, but a single missed read must not cut a healthy physical supply.
SPEED_VERIFY_ATTEMPTS = 2
SPEED_VERIFY_FAILURE_LIMIT = 4
SPEED_VERIFY_STALE_SECONDS = 3.0
STOP_VERIFY_ATTEMPTS = 3
# Physical LR7843 power is deliberately manual-only.  Automatic recovery may
# stop/relax a drive and record an unresolved condition, but it must never
# change GPIO17.  This is a policy constant so the contract is visible in
# status payloads and can be asserted by tests.
AUTOMATIC_MOTOR_POWER_CUT = False
MANUAL_POWER_CUT_CONFIRMATION_FIELD = "manual_confirmation"
# Current wiring: GPIO17 drives the LR7843 motor-supply switch.  The fan is
# hardwired always-on and deliberately has no GPIO object or software switch.
MOTOR_POWER_GPIO = 17
STATUS_REFRESH_INTERVAL = 0.8
OFFLINE_AXIS_RETRY_INTERVAL = 5.0
API_SHUTDOWN_AUTO_RETURN_RETRY_SECONDS = 2.5
API_SHUTDOWN_AUTO_RETURN_RETRY_INTERVAL_SECONDS = 0.25
API_SHUTDOWN_RUNTIME_CLOSE_TIMEOUT_SECONDS = 15.0
API_SHUTDOWN_PLANNED_MOTION_SETTLE_TIMEOUT_SECONDS = 15.0
API_SHUTDOWN_WORKER_JOIN_TIMEOUTS_SECONDS = (1.0, 2.5, 1.0, 1.0, 1.0, 1.0)
API_STATIONARY_CAPTURE_REAPER_TIMEOUT_SECONDS = 75.0
OFFLINE_AXIS_PROBE_TIMEOUT = 0.1
SYSTEM_HEALTH_REFRESH_INTERVAL = 5.0
EVENT_STATUS_LIMIT = 16
POWER_TRANSITION_EVENTS = frozenset({
    "motor_power_on",
    "motor_power_off",
    "motor_power_cut",
    "motor_power_change_failed",
    "motor_power_cut_failed",
})
IMU_OBSERVER_STATUS_PATH = Path("/run/pan-tilt-gimbal-imu-observer/status.json")
IMU_OBSERVER_STATUS_MAX_BYTES = 32 * 1024
IMU_STREAM_HZ_CHOICES = (52, 104, 208, 416)  # mirrors gimbalctl.hardware.imu_fifo.STREAM_HZ_CHOICES; a test keeps them equal
IMU_OBSERVER_STATUS_STALE_SECONDS = 3.0
IMU_EXPERIMENT_CAPTURE_REQUEST_PATH = Path("/run/pan-tilt-gimbal-imu-observer/experiment-capture-request.json")
IMU_EXPERIMENT_CAPTURE_STATUS_PATH = Path("/run/pan-tilt-gimbal-imu-observer/experiment-capture-status.json")
EXPERIMENT_IO_LOCK_TIMEOUT = 0.020
EXPERIMENT_CAN_WRITE_TIMEOUT = 0.020
EXPERIMENT_CAN_READ_TIMEOUT = 0.020
EXPERIMENT_CAPTURE_COMMAND_TIMEOUT = 3.0
EXPERIMENT_CAPTURE_POLL_SECONDS = 0.010
_CAMERA_STATUS_CACHE = gimbal_camera_host.CAMERA_STATUS_CACHE
