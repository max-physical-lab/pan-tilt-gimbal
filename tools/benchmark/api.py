"""HTTP implementation of ``GimbalPort`` for the Lyra control API (standard library only).

Mutating routes need an ``Idempotency-Key`` of the form ``<owner id>.<base36 ms>.<nonce>`` built from
``/api/status``; this mirrors tools/diagnostics/imu_motion/gimbal_api.py, which stays the reference.
"""

from __future__ import annotations

import json
import re
import time
import uuid
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

from benchmark.port import BenchmarkError, PathPlan, PowerReading, SetupLost

DEFAULT_CONTROL_URL = "http://100.99.30.38:8765"
DEFAULT_POWER_URL = "http://100.99.30.38:8766"
MUTATING_PREFIXES = ("/api/motor/", "/api/motion/", "/api/experiment/", "/api/power/")
SETTLE_RETRY_SECONDS = 30.0
ACK_RETRY_SECONDS = 8.0
READ_ATTEMPTS = 3  # a stalled read is retried twice: the API rings hold ~30 s of rows, so a late read loses nothing
ROW_PAGE = 512  # a page is ~300 bytes a row and the Pi serialises it on the control thread's CPU: keep pages small


class ApiError(BenchmarkError):
    def __init__(self, path: str, status: int | None, body: Any) -> None:
        self.path, self.status, self.body = path, status, body
        super().__init__(f"{path} failed: HTTP {status}: {str(body)[:300]}")


def _base36(value: int) -> str:
    digits = "0123456789abcdefghijklmnopqrstuvwxyz"
    out = ""
    while value:
        value, rest = divmod(value, 36)
        out = digits[rest] + out
    return out or "0"


def parse_plan(body: dict[str, Any]) -> PathPlan:
    """Normalise a planner answer. A started path reports ``planned_peaks_by_axis``; a preview reports ``axes[n].peaks``."""
    plan = body.get("path") if isinstance(body.get("path"), dict) else body
    peaks_raw = plan.get("planned_peaks_by_axis")
    if not isinstance(peaks_raw, dict) and isinstance(plan.get("axes"), dict):
        peaks_raw = {node: axis.get("peaks") for node, axis in plan["axes"].items() if isinstance(axis, dict)}
    if "duration_seconds" not in plan or not isinstance(peaks_raw, dict) or not all(isinstance(v, dict) for v in peaks_raw.values()):
        raise BenchmarkError(f"planner answer has no duration/peaks: {str(body)[:300]}")
    peaks = {
        int(node): (
            float(v["velocity_degrees_per_second"]),
            float(v["acceleration_degrees_per_second_squared"]),
            float(v["jerk_degrees_per_second_cubed"]),
        )
        for node, v in peaks_raw.items()
    }
    minimum = plan.get("minimum_duration_seconds_from_configured_limits", plan.get("minimum_duration_seconds"))
    return PathPlan(float(plan["duration_seconds"]), minimum, peaks, plan)


class HttpGimbal:
    real_time = True  # the clock is wall time, so the recorder polls from a background thread
    def __init__(self, control_url: str = DEFAULT_CONTROL_URL, power_url: str | None = DEFAULT_POWER_URL, *, timeout: float = 8.0) -> None:
        self._control = control_url.rstrip("/")
        self._power = power_url.rstrip("/") if power_url else None
        self._timeout = timeout
        self._owner: str | None = None
        self._offset_ms: float | None = None
        self.read_retries = 0  # GETs repeated after a transport failure; recorded in run.json

    # -- transport ---------------------------------------------------------------------------------------------
    def clock(self) -> float:
        return time.monotonic()

    def sleep(self, seconds: float) -> None:
        time.sleep(seconds)

    def _request(self, base: str, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        body = None if payload is None else json.dumps(payload).encode()
        headers = {"Content-Type": "application/json"} if body is not None else {}
        if body is not None and base == self._control and path.startswith(MUTATING_PREFIXES):
            headers["Idempotency-Key"] = self._mutation_key()
        request = Request(base + path, data=body, headers=headers, method="POST" if body is not None else "GET")
        started = time.monotonic()
        for attempt in range(READ_ATTEMPTS if body is None else 1):  # only reads are repeated; a command is never sent twice
            try:
                with urlopen(request, timeout=self._timeout) as response:
                    result = json.loads(response.read())
                break
            except HTTPError as exc:
                try:
                    detail: Any = json.loads(exc.read())
                except (ValueError, OSError):
                    detail = exc.reason
                raise ApiError(path, exc.code, detail) from exc
            except (URLError, OSError, TimeoutError, ValueError) as exc:
                if body is not None or attempt == READ_ATTEMPTS - 1:
                    raise ApiError(path, None, exc) from exc
                self.read_retries += 1  # the control runtime holds its lock through CAN timeouts, which stalls reads for seconds
        if path == "/api/status":
            self._remember_owner(result, elapsed_ms=(time.monotonic() - started) * 1000.0)
        return result

    def _remember_owner(self, result: dict[str, Any], *, elapsed_ms: float) -> None:
        gimbal = result.get("gimbal") if isinstance(result, dict) else None
        owner = gimbal.get("control_owner_instance_id") if isinstance(gimbal, dict) else None
        server_ms = gimbal.get("control_owner_time_unix_ms") if isinstance(gimbal, dict) else None
        if isinstance(owner, str) and re.fullmatch(r"[a-f0-9]{32}", owner) and isinstance(server_ms, (int, float)):
            self._owner = owner
            self._offset_ms = float(server_ms) - (time.time() * 1000.0 - elapsed_ms / 2.0)

    def _mutation_key(self) -> str:
        if self._owner is None:
            self.status()
        if self._owner is None or self._offset_ms is None:
            raise BenchmarkError("control owner identity/time unavailable; refusing a mutation")
        stamp = round(time.time() * 1000.0 + self._offset_ms)
        return f"{self._owner}.{_base36(stamp)}.{uuid.uuid4().hex}"

    def _post(self, path: str, payload: dict[str, Any]) -> dict[str, Any]:
        return self._request(self._control, path, payload)

    # -- reads -------------------------------------------------------------------------------------------------
    def status(self) -> dict[str, Any]:
        return self._request(self._control, "/api/status")["gimbal"]

    def power(self) -> PowerReading | None:
        if self._power is None:
            return None
        try:
            power = self._request(self._power, "/api/power-monitor/status")["power"]
        except (ApiError, KeyError):
            return None
        if not power.get("available"):
            return None
        watts = {int(c["id"].split("_")[1]): float(c["watts"]) for c in power["channels"] if c["id"].startswith("motor_")}
        return PowerReading(self.clock(), watts, any(c.get("shunt_saturated") for c in power["channels"]))

    def path_state(self) -> str | None:
        path = self._request(self._control, "/api/motion/position/path/status").get("path")
        return path.get("state") if isinstance(path, dict) else None

    def encoder_rows(self, node: int, after: int) -> tuple[list[dict[str, Any]], int]:
        return self._rows("encoder-trace", node, after, ROW_PAGE)

    def command_rows(self, node: int, after: int) -> tuple[list[dict[str, Any]], int]:
        return self._rows("trace", node, after, ROW_PAGE)  # the F5 trace endpoint caps a page at 2048 rows

    def _rows(self, kind: str, node: int, after: int, limit: int) -> tuple[list[dict[str, Any]], int]:
        body = self._request(self._control, f"/api/motion/position/{kind}?axis={node}&after_sequence={after}&limit={limit}")
        rows = body.get("samples", [])
        return rows, int(rows[-1]["sequence"]) if rows else after

    def preview(self, pan: float, tilt: float, t_ref_s: float, rate_hz: int) -> PathPlan:
        query = f"pan={pan}&tilt={tilt}&t_ref={t_ref_s}&rate={rate_hz}&points=2"
        deadline = time.monotonic() + SETTLE_RETRY_SECONDS
        while True:  # the preview, like a start, is refused (HTTP 200, status "blocked") until both axes are idle and settled
            body = self._request(self._control, f"/api/motion/position/preview?{query}")
            if body.get("status") != "blocked":
                return parse_plan(body)
            if "idle and settled" not in str(body.get("reason")) or time.monotonic() > deadline:
                raise BenchmarkError(f"preview refused: {body.get('reason')}")
            time.sleep(0.3)

    # -- commands ----------------------------------------------------------------------------------------------
    def enable_axis(self, node: int) -> None:
        self._post_idempotent("/api/motor/enable", {"node_id": node, "enabled": True})

    def set_encoder_auto_return(self, node: int, period_ms: int) -> None:
        self._post_idempotent("/api/motor/encoder-auto-return", {"node_id": node, "period_ms": period_ms})

    def _post_idempotent(self, path: str, payload: dict[str, Any], seconds: float = 15.0) -> None:
        """Setup commands that move nothing and mean the same when repeated (enable, streaming, reference, limits).

        The API refuses them (409) until the axes are idle and settled, and a busy CAN bus sometimes leaves a servo
        unanswered for one request (HTTP 400 CanTimeout); both are waited out instead of failing the run.
        """
        deadline = time.monotonic() + seconds
        while True:
            try:
                self._post(path, payload)
                return
            except ApiError as exc:
                transient = exc.status == 409 or (exc.status in (400, 503) and "CanTimeout" in str(exc.body) + str(exc))
                if not transient or time.monotonic() > deadline:
                    raise
                time.sleep(0.5)

    def capture_reference(self, node: int) -> None:
        self._post_idempotent("/api/motion/position/reference", {"node_id": node})

    def set_limits(self, node: int, velocity_dps: float, acceleration_dps2: float, jerk_dps3: float) -> None:
        self._post_idempotent("/api/motion/limits", {
            "node_id": node, "max_velocity_dps": velocity_dps,
            "max_acceleration_dps2": acceleration_dps2, "max_jerk_dps3": jerk_dps3,
        })

    def confirm_enabled(self) -> None:
        """Probe the CAN enable ack without moving: a path to the pose the axes already hold plans nothing
        ("already_at_target") but is refused, like any start, unless every axis's enable is confirmed.
        """
        body = {"action": "start", "t_ref_seconds": 10.0, "update_rate_hz": 200, "waypoints": [{"pan_degrees": 0.0, "tilt_degrees": 0.0}]}
        try:
            self._post("/api/motion/position/path", body)
        except ApiError as exc:
            if exc.status == 409 and "CAN enable must be confirmed" in str(exc.body):
                raise SetupLost("an unanswered CAN request dropped an axis's enable ack during setup") from exc
            raise

    def start_path(self, waypoints: list[tuple[float, float]], t_ref_s: float, rate_hz: int) -> PathPlan:
        body = {
            "action": "start", "t_ref_seconds": t_ref_s, "update_rate_hz": rate_hz,
            "waypoints": [{"pan_degrees": pan, "tilt_degrees": tilt} for pan, tilt in waypoints],
        }
        deadline = time.monotonic() + SETTLE_RETRY_SECONDS
        ack_deadline = time.monotonic() + ACK_RETRY_SECONDS
        while True:  # a new path needs both axes idle *and settled*; wait for the previous one to finish settling
            try:
                return parse_plan(self._post("/api/motion/position/path", body))
            except ApiError as exc:
                settling = exc.status == 409 and "active_t_ref_target_not_supported" in str(exc.body)
                # the runtime refuses a start while its enable cache has a hole (one unanswered CAN read); its telemetry sweep refills it
                unacked = exc.status == 409 and "CAN enable must be confirmed" in str(exc.body)
                if not (settling and time.monotonic() <= deadline) and not (unacked and time.monotonic() <= ack_deadline):
                    raise
                time.sleep(0.2 if settling else 0.5)

    def retarget(self, pan: float, tilt: float) -> None:
        self._post("/api/motion/position/path", {
            "action": "retarget_latest", "waypoints": [{"pan_degrees": pan, "tilt_degrees": tilt}],
        })

    def cancel_path(self) -> None:
        self._post("/api/motion/position/path", {"action": "cancel"})

    def release(self, node: int) -> None:
        self._post("/api/motion/position/release", {"node_id": node})

