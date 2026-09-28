"""Relative roll/pitch estimator for a compass-less, 52 Hz IMU stream."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import TypeAlias


Vector3: TypeAlias = tuple[float, float, float]
Quaternion: TypeAlias = tuple[float, float, float, float]
IDENTITY: Quaternion = (1.0, 0.0, 0.0, 0.0)
MAX_SAMPLE_AGE_SECONDS = 0.150
MAX_INTEGRATION_GAP_SECONDS = 0.150
MIN_ACCEL_G = 0.80
MAX_ACCEL_G = 1.20
PAN_STATIONARY_RATE_DPS = 0.25


def _norm(vector: Vector3) -> float:
    return math.sqrt(sum(component * component for component in vector))


def _unit(vector: Vector3) -> Vector3 | None:
    magnitude = _norm(vector)
    if not math.isfinite(magnitude) or magnitude < 1e-9:
        return None
    return tuple(component / magnitude for component in vector)  # type: ignore[return-value]


def _q_normalize(value: Quaternion) -> Quaternion:
    magnitude = math.sqrt(sum(component * component for component in value))
    if magnitude < 1e-12 or not math.isfinite(magnitude):
        return IDENTITY
    return tuple(component / magnitude for component in value)  # type: ignore[return-value]


def _q_multiply(left: Quaternion, right: Quaternion) -> Quaternion:
    lw, lx, ly, lz = left
    rw, rx, ry, rz = right
    return (
        lw * rw - lx * rx - ly * ry - lz * rz,
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
    )


def _q_rotate(rotation: Quaternion, vector: Vector3) -> Vector3:
    conjugate = (rotation[0], -rotation[1], -rotation[2], -rotation[3])
    pure = (0.0, *vector)
    rotated = _q_multiply(_q_multiply(rotation, pure), conjugate)
    return rotated[1], rotated[2], rotated[3]


def _q_from_vectors(source: Vector3, target: Vector3) -> Quaternion:
    source_unit, target_unit = _unit(source), _unit(target)
    if source_unit is None or target_unit is None:
        return IDENTITY
    dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(source_unit, target_unit, strict=True))))
    if dot < -0.999999:
        axis = _unit((1.0, 0.0, 0.0) if abs(source_unit[0]) < 0.8 else (0.0, 1.0, 0.0))
        assert axis is not None
        cross = (
            source_unit[1] * axis[2] - source_unit[2] * axis[1],
            source_unit[2] * axis[0] - source_unit[0] * axis[2],
            source_unit[0] * axis[1] - source_unit[1] * axis[0],
        )
        normalized = _unit(cross)
        assert normalized is not None
        return 0.0, *normalized
    cross = (
        source_unit[1] * target_unit[2] - source_unit[2] * target_unit[1],
        source_unit[2] * target_unit[0] - source_unit[0] * target_unit[2],
        source_unit[0] * target_unit[1] - source_unit[1] * target_unit[0],
    )
    return _q_normalize((1.0 + dot, *cross))


def _q_slerp(left: Quaternion, right: Quaternion, fraction: float) -> Quaternion:
    amount = max(0.0, min(1.0, fraction))
    dot = sum(a * b for a, b in zip(left, right, strict=True))
    if dot < 0:
        right = tuple(-component for component in right)  # type: ignore[assignment]
        dot = -dot
    if dot > 0.9995:
        return _q_normalize(tuple(a + amount * (b - a) for a, b in zip(left, right, strict=True)))  # type: ignore[arg-type]
    theta = math.acos(max(-1.0, min(1.0, dot)))
    sine = math.sin(theta)
    a_scale = math.sin((1 - amount) * theta) / sine
    b_scale = math.sin(amount * theta) / sine
    return _q_normalize(tuple(a_scale * a + b_scale * b for a, b in zip(left, right, strict=True)))  # type: ignore[arg-type]


def _q_integrate_body_rate(rotation: Quaternion, rate_radians: Vector3, elapsed: float) -> Quaternion:
    magnitude = _norm(rate_radians)
    if magnitude < 1e-12 or elapsed <= 0:
        return rotation
    half_angle = magnitude * elapsed / 2
    scale = math.sin(half_angle) / magnitude
    delta = (math.cos(half_angle), *(component * scale for component in rate_radians))
    return _q_normalize(_q_multiply(rotation, delta))  # type: ignore[arg-type]


@dataclass(frozen=True, slots=True)
class AttitudeResult:
    roll_degrees: float | None
    pitch_degrees: float | None
    quality: str
    reason: str | None
    age_seconds: float | None
    rate_hz: float | None
    sequence: int | None
    dropped_samples: int
    pan_compensated: bool


class RelativeAttitudeEstimator:
    """Fuse gyro and gravity direction; yaw is deliberately not exposed.

    The Pan correction assumes the calibrated Pan axis is parallel to the
    reference gravity vector. Its sign is a constructor parameter and must be
    verified on the physical assembly before results are called calibrated.
    """

    def __init__(self, *, pan_direction_sign: int | None = None, correction_rate: float = 0.45) -> None:
        if pan_direction_sign not in (None, -1, 1):
            raise ValueError("pan_direction_sign must be -1, 1, or None")
        if not math.isfinite(correction_rate) or correction_rate < 0:
            raise ValueError("correction_rate must be finite and non-negative")
        self.pan_direction_sign = pan_direction_sign
        self.correction_rate = correction_rate
        self.gravity_reference: Vector3 | None = None
        self.gyro_bias: Vector3 = (0.0, 0.0, 0.0)
        self.rotation: Quaternion = IDENTITY
        self.source_id: str | None = None
        self.previous_monotonic: float | None = None
        self.last_received_monotonic: float | None = None
        self.last_sample_monotonic: float | None = None
        self.last_rate_hz: float | None = None
        self.last_sequence: int | None = None
        self.dropped_samples = 0
        self._last_server_drop_total: int | None = None
        self.stream_resets = 0
        self._rate_times: list[float] = []
        self._last_reason: str | None = "baseline_unavailable"
        self._last_quality = "uncalibrated"
        self._pan_compensated = False

    def set_reference(self, gravity_g: object, validated_gyro_bias_dps: object = None) -> None:
        gravity = _vector(gravity_g)
        normalized = _unit(gravity) if gravity is not None else None
        if normalized is None or not MIN_ACCEL_G <= _norm(gravity) <= MAX_ACCEL_G:
            self.gravity_reference = None
            self.gyro_bias = (0.0, 0.0, 0.0)
            self.rotation = IDENTITY
            self.previous_monotonic = None
            self._pan_compensated = False
            self._last_quality = "uncalibrated"
            self._last_reason = "reference_gravity_unavailable"
            return
        # The observer's baseline gyro mean is explicitly not a proven sensor bias.
        # Only apply a bias when a separate, validated calibration supplies it.
        bias = _vector(validated_gyro_bias_dps) or (0.0, 0.0, 0.0)
        if normalized != self.gravity_reference or bias != self.gyro_bias:
            self.rotation = IDENTITY
            self.previous_monotonic = None
        self.gravity_reference = normalized
        self.gyro_bias = bias

    def reset_stream(self, source_id: str | None = None) -> None:
        self.source_id = source_id
        self.rotation = IDENTITY
        self.previous_monotonic = None
        self.last_received_monotonic = None
        self.last_sample_monotonic = None
        self.last_sequence = None
        self._last_server_drop_total = None
        self._rate_times.clear()
        self.last_rate_hz = None
        self._last_quality = "degraded"
        self._last_reason = "stream_reconnected"
        self.stream_resets += 1

    def process(
        self,
        sample: dict[str, object],
        *,
        received_monotonic: float,
        pan_rate_dps: float | None,
        pan_direction_verified: bool,
    ) -> AttitudeResult:
        source_id = sample.get("source_id")
        sequence = sample.get("sequence")
        timestamp = _finite(sample.get("gyro_monotonic"))
        gyro = _vector(sample.get("gyro_dps"))
        accel = _vector(sample.get("accel_g"))
        accel_timestamp = _finite(sample.get("accel_monotonic"))
        if (
            not isinstance(source_id, str)
            or not source_id
            or not isinstance(sequence, int)
            or isinstance(sequence, bool)
            or sequence < 1
            or gyro is None
            or timestamp is None
        ):
            self._last_quality, self._last_reason = "degraded", "invalid_imu_sample"
            return self.snapshot(received_monotonic)
        if self.source_id is not None and source_id != self.source_id:
            self.reset_stream(source_id)
        elif self.source_id is None:
            self.source_id = source_id
        previous_sequence = self.last_sequence
        if previous_sequence is not None and sequence <= previous_sequence:
            self._last_quality, self._last_reason = "degraded", "duplicate_or_out_of_order_sample"
            return self.snapshot(received_monotonic)
        server_drops = sample.get("dropped_before")
        server_drop_delta = 0
        if isinstance(server_drops, int) and not isinstance(server_drops, bool) and server_drops >= 0:
            if self._last_server_drop_total is None or server_drops < self._last_server_drop_total:
                # The SSE subscriber counter starts at zero for a new connection.
                # Sequence gaps cover any overlap, so count the current counter
                # and then de-duplicate against sequence evidence below.
                server_drop_delta = server_drops
            else:
                server_drop_delta = max(0, server_drops - self._last_server_drop_total)
            self._last_server_drop_total = server_drops
        sequence_gap = previous_sequence is not None and sequence > previous_sequence + 1
        sequence_gap_count = 0
        if sequence_gap:
            sequence_gap_count = sequence - previous_sequence - 1
        # The SSE transport reports a cumulative drop count, while sequence
        # gaps report the same lost events. Count the larger evidence once.
        observed_drops = max(server_drop_delta, sequence_gap_count)
        self.dropped_samples += observed_drops
        self.last_sequence = sequence

        # Both timestamps use Lyra's monotonic clock. A delayed SSE queue must
        # not renew freshness merely because an old measurement arrived now.
        sample_age = received_monotonic - timestamp
        if sample_age > MAX_SAMPLE_AGE_SECONDS:
            self._pan_compensated = False
            return self.snapshot(received_monotonic)
        if sample_age < -0.050:
            self._last_quality, self._last_reason = "degraded", "imu_timestamp_in_future"
            self._pan_compensated = False
            return self.snapshot(received_monotonic)

        self.last_received_monotonic = received_monotonic
        self.last_sample_monotonic = timestamp
        self._rate_times.append(timestamp)
        self._rate_times = self._rate_times[-53:]
        if len(self._rate_times) >= 2:
            span = self._rate_times[-1] - self._rate_times[0]
            self.last_rate_hz = round((len(self._rate_times) - 1) / span, 2) if span > 0 else None

        if self.gravity_reference is None:
            self._last_quality, self._last_reason = "uncalibrated", "baseline_unavailable"
            self.previous_monotonic = timestamp
            return self.snapshot(received_monotonic)

        elapsed = timestamp - self.previous_monotonic if self.previous_monotonic is not None else None
        self.previous_monotonic = timestamp
        if elapsed is None or elapsed <= 0 or elapsed > MAX_INTEGRATION_GAP_SECONDS:
            self._last_quality = "degraded"
            self._last_reason = "sample_gap" if elapsed is not None else "awaiting_second_sample"
            if accel is not None and self._accel_usable(accel, timestamp, accel_timestamp):
                self.rotation = _q_from_vectors(accel, self.gravity_reference)
            self._pan_compensated = False
            return self.snapshot(received_monotonic)
        if observed_drops:
            self._last_quality, self._last_reason = "degraded", "stream_samples_dropped"
            if accel is not None and self._accel_usable(accel, timestamp, accel_timestamp):
                self.rotation = _q_from_vectors(accel, self.gravity_reference)
            self._pan_compensated = False
            return self.snapshot(received_monotonic)

        corrected = tuple(gyro[index] - self.gyro_bias[index] for index in range(3))
        pan_rate_available = pan_rate_dps is not None and math.isfinite(pan_rate_dps)
        pan_stationary = pan_rate_available and abs(pan_rate_dps) <= PAN_STATIONARY_RATE_DPS
        pan_motion_verified = (
            pan_rate_available
            and pan_direction_verified
            and self.pan_direction_sign is not None
        )
        pan_ok = pan_stationary or pan_motion_verified
        pan_compensated = False
        if pan_motion_verified and not pan_stationary:
            gravity_body = _q_rotate(
                (self.rotation[0], -self.rotation[1], -self.rotation[2], -self.rotation[3]),
                self.gravity_reference,
            )
            axis = _unit(gravity_body)
            if axis is not None:
                pan_rate = math.radians(pan_rate_dps * self.pan_direction_sign)
                corrected = tuple(corrected[index] - axis[index] * math.degrees(pan_rate) for index in range(3))
                pan_compensated = True
        rate_radians = tuple(math.radians(component) for component in corrected)
        self.rotation = _q_integrate_body_rate(self.rotation, rate_radians, elapsed)  # type: ignore[arg-type]

        accel_usable = accel is not None and self._accel_usable(accel, timestamp, accel_timestamp)
        if accel_usable:
            correction = _q_from_vectors(accel, self.gravity_reference)
            alpha = 1.0 - math.exp(-self.correction_rate * elapsed)
            self.rotation = _q_slerp(self.rotation, correction, alpha)

        self._pan_compensated = pan_compensated
        if not accel_usable:
            self._last_quality, self._last_reason = "degraded", "acceleration_unreliable"
        elif not pan_ok:
            self._last_quality, self._last_reason = "degraded", "pan_compensation_unverified"
        elif observed_drops:
            self._last_quality, self._last_reason = "degraded", "stream_samples_dropped"
        else:
            self._last_quality, self._last_reason = "fresh", None
        return self.snapshot(received_monotonic)

    @staticmethod
    def _accel_usable(accel: Vector3, gyro_timestamp: float, accel_timestamp: float | None) -> bool:
        magnitude = _norm(accel)
        return (
            MIN_ACCEL_G <= magnitude <= MAX_ACCEL_G
            and accel_timestamp is not None
            and abs(accel_timestamp - gyro_timestamp) <= 0.040
        )

    def snapshot(self, now_monotonic: float) -> AttitudeResult:
        age = (
            max(0.0, now_monotonic - self.last_sample_monotonic)
            if self.last_sample_monotonic is not None
            else None
        )
        if age is None and self._last_reason == "imu_timestamp_in_future":
            return AttitudeResult(None, None, "degraded", self._last_reason, age, self.last_rate_hz,
                                  self.last_sequence, self.dropped_samples, False)
        if age is None or age > MAX_SAMPLE_AGE_SECONDS:
            return AttitudeResult(None, None, "stale", "imu_sample_stale", age, self.last_rate_hz,
                                  self.last_sequence, self.dropped_samples, False)
        if self._last_quality == "uncalibrated":
            return AttitudeResult(None, None, self._last_quality, self._last_reason, age, self.last_rate_hz,
                                  self.last_sequence, self.dropped_samples, False)
        roll, pitch = _euler_roll_pitch(self.rotation)
        return AttitudeResult(roll, pitch, self._last_quality, self._last_reason, age, self.last_rate_hz,
                              self.last_sequence, self.dropped_samples, self._pan_compensated)


def _finite(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


def _vector(value: object) -> Vector3 | None:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        return None
    normalized = tuple(_finite(component) for component in value)
    if any(component is None for component in normalized):
        return None
    return normalized  # type: ignore[return-value]


def _euler_roll_pitch(rotation: Quaternion) -> tuple[float, float]:
    w, x, y, z = rotation
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch_term = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(pitch_term)
    return math.degrees(roll), math.degrees(pitch)
