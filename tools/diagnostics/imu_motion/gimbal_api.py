"""HTTP API client for gimbal motor control and status queries."""

from __future__ import annotations

import json
import re
import time
import uuid
from typing import Any
from urllib.error import URLError
from urllib.request import Request, urlopen

from imu_motion.definitions import MUTATING_API_PATHS, NODE_ID


class GimbalApi:
    def __init__(self, base_url: str, timeout: float = 2.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout
        self.control_owner_id: str | None = None
        self.control_owner_server_clock_offset_ms: float | None = None
        self.operator_claim: str | None = None

    @staticmethod
    def _base36(value: int) -> str:
        digits = "0123456789abcdefghijklmnopqrstuvwxyz"
        encoded = ""
        while value:
            value, remainder = divmod(value, 36)
            encoded = digits[remainder] + encoded
        return encoded or "0"

    def _new_mutation_key(self) -> str:
        if self.control_owner_id is None or self.control_owner_server_clock_offset_ms is None:
            self.status()
        if self.control_owner_id is None or self.control_owner_server_clock_offset_ms is None:
            raise RuntimeError("control owner identity/time is unavailable; refusing mutation")
        timestamp_ms = round(time.time_ns() / 1_000_000 + self.control_owner_server_clock_offset_ms)
        return f"{self.control_owner_id}.{self._base36(timestamp_ms)}.{uuid.uuid4().hex}"

    def _record_status_clock(self, result: dict[str, Any], elapsed_ms: float, page_age_ms: float) -> None:
        gimbal = result.get("gimbal")
        if not isinstance(gimbal, dict):
            self.control_owner_id = None
            self.control_owner_server_clock_offset_ms = None
            return
        owner_id = gimbal.get("control_owner_instance_id")
        server_time_ms = gimbal.get("control_owner_time_unix_ms")
        if (
            not isinstance(owner_id, str)
            or re.fullmatch(r"[a-f0-9]{32}", owner_id) is None
            or isinstance(server_time_ms, bool)
            or not isinstance(server_time_ms, (int, float))
        ):
            self.control_owner_id = None
            self.control_owner_server_clock_offset_ms = None
            return
        self.control_owner_id = owner_id
        self.control_owner_server_clock_offset_ms = server_time_ms + page_age_ms - (
            time.time_ns() / 1_000_000 - max(0.0, elapsed_ms) / 2
        )

    def _request(self, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        body = None if payload is None else json.dumps(payload).encode()
        headers = {"Content-Type": "application/json"} if body is not None else {}
        if body is not None and path in MUTATING_API_PATHS:
            headers["Idempotency-Key"] = self._new_mutation_key()
        request = Request(
            self.base_url + path,
            data=body,
            headers=headers,
            method="POST" if body is not None else "GET",
        )
        started = time.monotonic()
        try:
            with urlopen(request, timeout=self.timeout) as response:
                result = json.loads(response.read())
                page_age_ms = float(response.headers.get("X-Response-Age-Seconds") or 0.0) * 1000.0
        except (OSError, URLError, TimeoutError) as exc:
            raise RuntimeError(f"gimbal API {path} failed: {exc}") from exc
        elapsed_ms = (time.monotonic() - started) * 1000.0
        result["_client_elapsed_ms"] = elapsed_ms
        if path == "/api/status":
            self._record_status_clock(result, elapsed_ms, page_age_ms)
        return result

    def status(self) -> dict[str, Any]:
        result = self._request("/api/status")
        return result["gimbal"]

    def speed(self, speed_rpm: int) -> dict[str, Any]:
        command = {"node_id": NODE_ID, "speed_rpm": speed_rpm, "wait_seconds": self.timeout}
        if speed_rpm != 0:
            if self.operator_claim is None:
                self.operator_claim = self._claim_axis()
            command["operator_claim"] = self.operator_claim
        result = self._request("/api/motor/speed", command)
        if result.get("status") != "ok" or result.get("verification") != "verified":
            raise RuntimeError(f"speed command not verified: {result}")
        return result

    def _claim_axis(self) -> str:
        """Become the axis's operator; a run that loses the axis afterwards fails instead of taking it back."""

        held = self.status()["safety"]["axes"][str(NODE_ID)]["operator_claim"]
        claim = {"node_id": NODE_ID, "replaces": held, "wait_seconds": self.timeout}
        return self._request("/api/motor/speed/claim", claim)["operator_claim"]

    def heartbeat(self, speed_rpm: int, lease_generation: int) -> dict[str, Any]:
        result = self._request(
            "/api/motor/speed/heartbeat",
            {
                "node_id": NODE_ID,
                "speed_rpm": speed_rpm,
                "lease_generation": lease_generation,
            },
        )
        if result.get("status") != "renewed" or result.get("can_command_sent") is not False:
            raise RuntimeError(f"speed lease heartbeat was not a no-CAN renewal: {result}")
        return result

    def motion_trace(self) -> dict[str, Any]:
        return self._request("/api/motion-trace?axis=1&limit=4096")
