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
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

from benchmark.imu import SshImuStream
from benchmark.port import BenchmarkError, CanCounters, PowerReading, SetupLost

DEFAULT_CONTROL_URL = "http://100.99.30.38:8765"
DEFAULT_POWER_URL = "http://100.99.30.38:8766"
DEFAULT_SSH_USER = "chenliangyu"  # the IMU stream is loopback-only on the Pi, so it is read through ssh
MUTATING_PREFIXES = ("/api/motor/", "/api/motion/", "/api/experiment/", "/api/power/")
SETTLE_RETRY_SECONDS = 120.0  # a 30 s soak was seen to leave the runtime refusing a new start for over a minute
ACK_RETRY_SECONDS = 8.0
START_TIMEOUT_SECONDS = 60.0  # the runtime plans the whole path before it answers a start: seconds for a dozen waypoints on the Pi
READ_ATTEMPTS = 3  # a stalled read is retried twice: the API rings hold ~30 s of rows, so a late read loses nothing
RELEASE_FIELDS = ("release_id", "artifact_sha256", "process_started_at", "process_instance_id")
RESPONSE_AGE_HEADER = "X-Response-Age-Seconds"  # how long ago the shared status page was built; absent on an older runtime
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


class HttpGimbal:
    real_time = True  # the clock is wall time, so the recorder polls from a background thread
    def __init__(
        self, control_url: str = DEFAULT_CONTROL_URL, power_url: str | None = DEFAULT_POWER_URL, *, timeout: float = 8.0, imu_ssh: str | None = None,
    ) -> None:
        self._control = control_url.rstrip("/")
        self._imu = SshImuStream(imu_ssh or f"{DEFAULT_SSH_USER}@{urlsplit(control_url).hostname}")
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

    def _request(self, base: str, path: str, payload: dict[str, Any] | None = None, *, timeout: float | None = None) -> dict[str, Any]:
        body = None if payload is None else json.dumps(payload).encode()
        headers = {"Content-Type": "application/json"} if body is not None else {}
        if body is not None and base == self._control and path.startswith(MUTATING_PREFIXES):
            headers["Idempotency-Key"] = self._mutation_key()
        request = Request(base + path, data=body, headers=headers, method="POST" if body is not None else "GET")
        started = time.monotonic()
        for attempt in range(READ_ATTEMPTS if body is None else 1):  # only reads are repeated; a command is never sent twice
            try:
                with urlopen(request, timeout=timeout or self._timeout) as response:
                    result = json.loads(response.read())
                    page_age = float(response.headers.get(RESPONSE_AGE_HEADER) or 0.0)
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
            result["_page_age_s"] = page_age
            self._remember_owner(result, elapsed_ms=(time.monotonic() - started) * 1000.0)
        return result

    def _remember_owner(self, result: dict[str, Any], *, elapsed_ms: float) -> None:
        gimbal = result.get("gimbal") if isinstance(result, dict) else None
        owner = gimbal.get("control_owner_instance_id") if isinstance(gimbal, dict) else None
        server_ms = gimbal.get("control_owner_time_unix_ms") if isinstance(gimbal, dict) else None
        if isinstance(owner, str) and re.fullmatch(r"[a-f0-9]{32}", owner) and isinstance(server_ms, (int, float)):
            self._owner = owner
            self._offset_ms = float(server_ms) + result["_page_age_s"] * 1000.0 - (time.time() * 1000.0 - elapsed_ms / 2.0)

    def _mutation_key(self) -> str:
        if self._owner is None:
            self.status()
        if self._owner is None or self._offset_ms is None:
            raise BenchmarkError("control owner identity/time unavailable; refusing a mutation")
        stamp = round(time.time() * 1000.0 + self._offset_ms)
        return f"{self._owner}.{_base36(stamp)}.{uuid.uuid4().hex}"

    def _post(self, path: str, payload: dict[str, Any], *, timeout: float | None = None) -> dict[str, Any]:
        return self._request(self._control, path, payload, timeout=timeout)

    # -- reads -------------------------------------------------------------------------------------------------
    def status(self) -> dict[str, Any]:
        return self._request(self._control, "/api/status")["gimbal"]

    def release_identity(self) -> dict[str, Any]:
        """What the runtime process was started from (``RELEASE_FIELDS``), from the status page."""
        identity = self.status().get("runtime_release")
        if not isinstance(identity, dict) or not identity.get("release_id"):
            raise BenchmarkError("the status page names no runtime release: a record that cannot say which runtime flew it is not comparable")
        return {field: identity.get(field) for field in RELEASE_FIELDS}

    def motion_snapshot(self) -> dict[str, Any]:
        """The position runtime's own snapshot (what its planner reads), from the status page."""
        snapshot = self.status().get("motion_control")
        if not isinstance(snapshot, dict) or "axes" not in snapshot:
            raise BenchmarkError("the status page carries no motion_control snapshot")
        return snapshot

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

    def can_counters(self) -> CanCounters | None:
        """Frame counters of the CAN owner; None when a (secondary) read fails or the runtime does not publish them."""
        started = self.clock()
        try:
            page = self._request(self._control, "/api/status")
            status = page["gimbal"]
            transport = status["can_transport"]
            pacer, receive = transport.get("f5_pacer") or {}, status["encoder_feedback"]["receive"]  # a fresh owner has no pacer until its first path
            slot, axes = pacer.get("slot_polls") or {}, (status["encoder_feedback"].get("axes") or {}).values()  # absent on a runtime that predates slot polling
            age = transport.get("age_seconds", status.get("status_age_seconds"))  # an older runtime serves can_transport from its status snapshot
            ended = self.clock()
            return CanCounters(
                (started + ended) / 2.0, int(pacer.get("frames_sent") or 0), int(pacer.get("relayed_writes") or 0),
                int(receive["received_frames"]), int(receive["unrelated_frames"]),
                int(receive.get("receive_errors") or 0), int(receive.get("invalid_frames") or 0),
                int((status["encoder_feedback"].get("adapter") or {}).get("bell") or 0),
                int(pacer.get("polls_scheduled") or 0), int(pacer.get("polls_sent") or 0), int(pacer.get("polls_fenced") or 0), int(pacer.get("polls_failed") or 0),
                int(slot.get("skipped") or 0) + int(slot.get("errors") or 0),  # slots that carried no query: refused (or failed) at reservation
                sum(int(axis.get("poll_timeouts") or 0) for axis in axes), sum(int(axis.get("poll_ambiguous_replies") or 0) for axis in axes),
                pacer_age_s=float(age) + page["_page_age_s"] if isinstance(age, (int, float)) and not isinstance(age, bool) else None,
                t_error_s=(ended - started) / 2.0,
            )
        except (ApiError, KeyError, TypeError, ValueError):
            return None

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

    # -- commands ----------------------------------------------------------------------------------------------
    def enable_axis(self, node: int) -> None:
        self._post_idempotent("/api/motor/enable", {"node_id": node, "enabled": True})

    def set_encoder_auto_return(self, node: int, period_ms: int, allow_unsafe: bool = False) -> None:
        self._post_idempotent("/api/motor/encoder-auto-return", {"node_id": node, "period_ms": period_ms} | ({"allow_unsafe_period": True} if allow_unsafe else {}))

    def _post_idempotent(self, path: str, payload: dict[str, Any], seconds: float = 15.0) -> None:
        """Setup commands that move nothing and mean the same when repeated (enable, streaming, reference).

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

    def confirm_enabled(self, rate_hz: int | None = None, encoder_poll_hz: int | None = None) -> None:
        """Probe the CAN enable ack without moving: a path to the pose the axes already hold plans nothing
        ("already_at_target") but is refused, like any start, unless every axis's enable is confirmed.

        With ``encoder_poll_hz`` the probe carries it too and the runtime must echo it: a runtime that predates slot polling
        ignores the field and would fly the real path with no encoder samples at all, so that is found out here, before anything moves.
        """
        body = {"action": "start", "t_ref_seconds": 10.0, "update_rate_hz": rate_hz or 200, "wait_seconds": self._timeout, "waypoints": [{"pan_degrees": 0.0, "tilt_degrees": 0.0}]}
        if encoder_poll_hz:
            body["encoder_poll_hz"] = encoder_poll_hz
        deadline = time.monotonic() + SETTLE_RETRY_SECONDS
        while True:
            try:
                reply = self._post("/api/motion/position/path", body)
                if encoder_poll_hz and reply.get("encoder_poll_hz") != encoder_poll_hz:
                    raise BenchmarkError(
                        f"the control runtime did not take encoder_poll_hz {encoder_poll_hz} (it answered {reply.get('encoder_poll_hz')!r}): it predates slot polling, release the control-runtime component first"
                    )
                return
            except ApiError as exc:
                if exc.status == 409 and "CAN enable must be confirmed" in str(exc.body):
                    raise SetupLost("an unanswered CAN request dropped an axis's enable ack during setup") from exc
                if not (exc.status == 409 and "active_t_ref_target_not_supported" in str(exc.body) and time.monotonic() <= deadline):
                    raise  # right after a reference capture the axes are not yet settled: that is waited out, like at a real start
                time.sleep(0.2)

    def start_path(self, waypoints: list[tuple[float, float]], t_ref_s: float, rate_hz: int, encoder_poll_hz: int | None = None) -> dict[str, Any]:
        body = {
            "action": "start", "t_ref_seconds": t_ref_s, "update_rate_hz": rate_hz, "wait_seconds": START_TIMEOUT_SECONDS,
            "waypoints": [{"pan_degrees": pan, "tilt_degrees": tilt} for pan, tilt in waypoints],
        } | ({"encoder_poll_hz": encoder_poll_hz} if encoder_poll_hz else {})
        deadline = time.monotonic() + SETTLE_RETRY_SECONDS
        ack_deadline = time.monotonic() + ACK_RETRY_SECONDS
        while True:  # a new path needs both axes idle *and settled*; wait for the previous one to finish settling
            try:
                return self._post("/api/motion/position/path", body, timeout=START_TIMEOUT_SECONDS)
            except ApiError as exc:
                settling = exc.status == 409 and "active_t_ref_target_not_supported" in str(exc.body)
                # the runtime refuses a start while its enable cache has a hole (one unanswered CAN read); its telemetry sweep refills it
                unacked = exc.status == 409 and "CAN enable must be confirmed" in str(exc.body)
                if not (settling and time.monotonic() <= deadline) and not (unacked and time.monotonic() <= ack_deadline):
                    raise
                time.sleep(0.2 if settling else 0.5)

    def cancel_path(self) -> None:
        self._post("/api/motion/position/path", {"action": "cancel"})

    def release(self, node: int) -> None:
        self._post("/api/motion/position/release", {"node_id": node})

    # -- IMU (read over ssh: the Pi serves its IMU stream on loopback only) ----------------------------------------
    def start_imu(self) -> None:
        self._imu.start()

    def stop_imu(self) -> None:
        self._imu.stop()

    def imu_rows(self, after: int) -> tuple[list[dict[str, Any]], int]:
        return self._imu.rows(after)
