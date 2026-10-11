"""Experiment capture request and response handling for IMU data recording."""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import time
from datetime import datetime, timezone
from typing import Any

from gimbalctl.hardware.imu import ImuSample
from imu_observer.config import CAPTURE_OWNER_MAX_AGE_SECONDS


class CaptureHandlerMixin:
    """Mixin providing experiment capture lifecycle and request handling."""

    def _write_capture_status(self, state: str, **details: Any) -> None:
        self.capture_status_path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.capture_status_path.with_name(
            f".{self.capture_status_path.name}.{os.getpid()}.tmp"
        )
        payload = {
            "state": state,
            "request_id": self._capture_request_id,
            "run_id": self._capture_run_id,
            "session_id": self._capture_session_id,
            "sample_count": self._capture_samples,
            "path": str(self._capture_path) if self._capture_path else None,
            "status_monotonic": time.monotonic(),
            **details,
        }
        temporary.write_text(json.dumps(payload, ensure_ascii=False) + "\n", encoding="utf-8")
        temporary.replace(self.capture_status_path)

    @staticmethod
    def _valid_capture_run_id(value: object) -> bool:
        return isinstance(value, str) and re.fullmatch(r"[0-9a-f]{8}-[0-9a-f]{4}-[1-8][0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}", value) is not None

    @staticmethod
    def _valid_capture_request_id(value: object) -> bool:
        return isinstance(value, str) and re.fullmatch(r"[0-9a-f]{8}-[0-9a-f]{4}-[1-8][0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}", value) is not None

    def _capture_owner_state(self, session_id: str) -> tuple[str, str]:
        latest, _history, error = self.api.snapshot()
        if not isinstance(latest, dict):
            return "unknown", error or "gimbal API has not produced a status sample"
        received = latest.get("received_monotonic")
        age = time.monotonic() - received if isinstance(received, (int, float)) else math.inf
        if not math.isfinite(age) or age < 0 or age > CAPTURE_OWNER_MAX_AGE_SECONDS:
            return "unknown", "gimbal API session status is stale"
        gimbal = latest.get("gimbal")
        if not isinstance(gimbal, dict):
            return "unknown", "gimbal API has not yet published experiment ownership"

        owners = (
            (
                "experiment",
                {"preflight", "calibrating", "running", "stopping"},
            ),
        )
        matching_owner: tuple[str, str] | None = None
        for owner_key, active_states in owners:
            owner = gimbal.get(owner_key)
            if not isinstance(owner, dict):
                continue
            owner_session_id = owner.get("session_id")
            owner_state = owner.get("state")
            if owner_session_id == session_id:
                if owner_state not in active_states:
                    return "inactive", f"{owner_key} is not active: {owner_state}"
                matching_owner = (owner_key, str(owner_state))
            elif owner_state in active_states:
                return "inactive", "another experiment session owns the active capture channel"

        if matching_owner is not None:
            return "active", ""
        return "unknown", "gimbal API has not yet observed the requested experiment session"

    def _read_capture_request(self) -> dict[str, Any] | None:
        try:
            if self.capture_request_path.stat().st_size > 4096:
                raise ValueError("experiment capture request exceeds size limit")
            request = json.loads(self.capture_request_path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return None
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            self._write_capture_status("error", error=f"invalid_request: {type(exc).__name__}: {exc}")
            return None
        return request if isinstance(request, dict) else None

    def _handle_capture_request(self) -> None:
        request = self._read_capture_request()
        if request is None:
            return
        request_id = request.get("request_id")
        if not self._valid_capture_request_id(request_id) or request_id == self._capture_request_id:
            return
        action = request.get("action")
        run_id = request.get("run_id")
        session_id = request.get("session_id")
        if action not in {"start", "stop"}:
            self._capture_request_id = request_id
            self._write_capture_status("error", request_id=request_id, error="unsupported_action")
            return
        if not self._valid_capture_run_id(run_id):
            self._capture_request_id = request_id
            self._write_capture_status("error", request_id=request_id, error="invalid_run_id")
            return
        if not self._valid_capture_run_id(session_id):
            self._capture_request_id = request_id
            self._write_capture_status("error", request_id=request_id, error="invalid_session_id")
            return
        if action == "start":
            if self._capture_file is not None:
                self._capture_request_id = request_id
                self._write_capture_status(
                    "error",
                    request_id=request_id,
                    requested_run_id=run_id,
                    error="another_capture_is_active",
                )
                return
            owner_state, owner_reason = self._capture_owner_state(session_id)
            if owner_state == "unknown":
                now = time.monotonic()
                if (
                    self._capture_pending_request_id != request_id
                    or now - self._capture_pending_status_at >= 0.5
                ):
                    self._capture_pending_request_id = request_id
                    self._capture_pending_status_at = now
                    self._write_capture_status(
                        "waiting_for_api_status",
                        request_id=request_id,
                        requested_run_id=run_id,
                        session_id=session_id,
                        error=owner_reason,
                    )
                return
            if owner_state != "active":
                self._capture_request_id = request_id
                self._capture_pending_request_id = None
                self._write_capture_status(
                    "error",
                    request_id=request_id,
                    requested_run_id=run_id,
                    session_id=session_id,
                    error=f"capture_owner_inactive: {owner_reason}",
                )
                return
            self._capture_request_id = request_id
            self._capture_pending_request_id = None
            self.experiment_root.mkdir(parents=True, exist_ok=True)
            run_dir = self.experiment_root / run_id
            try:
                run_dir.mkdir(mode=0o700, parents=False, exist_ok=False)
                (run_dir / "request.json").write_text(
                    json.dumps(request, ensure_ascii=False, sort_keys=True) + "\n",
                    encoding="utf-8",
                )
                self._capture_file = (run_dir / "imu.jsonl").open("xb")
            except OSError as exc:
                self._write_capture_status(
                    "error",
                    requested_run_id=run_id,
                    error=f"capture_open_failed: {type(exc).__name__}: {exc}",
                )
                return
            self._capture_run_id = run_id
            self._capture_session_id = session_id
            self._capture_path = run_dir / "imu.jsonl"
            self._capture_samples = 0
            self._capture_buffered_samples = 0
            self._capture_error = None
            self._write_capture_status(
                "capturing",
                request_id=request_id,
                started_at_utc=datetime.now(timezone.utc).isoformat(),
            )
            return
        if action == "stop":
            self._capture_request_id = request_id
            self._capture_pending_request_id = None
            if (
                self._capture_file is None
                or self._capture_run_id != run_id
                or self._capture_session_id != session_id
            ):
                self._write_capture_status(
                    "error",
                    request_id=request_id,
                    requested_run_id=run_id,
                    session_id=session_id,
                    error="capture_run_or_session_not_active",
                )
                return
            self._finalize_capture("complete")
            return

    def _close_orphaned_capture_if_needed(self) -> None:
        if self._capture_file is None or self._capture_session_id is None:
            return
        owner_state, reason = self._capture_owner_state(self._capture_session_id)
        # A transiently stale/unavailable API snapshot is not proof that the
        # experiment ended. Keep collecting until the owner is explicitly
        # observed as inactive; the runner's stop request finalizes normally.
        if owner_state == "inactive":
            self._finalize_capture("orphaned", error=f"capture owner is no longer live: {reason}")

    def _capture_imu_sample(self, sample: ImuSample) -> None:
        if self._capture_file is None:
            return
        record = {
            "monotonic": sample.monotonic,
            "gyro_monotonic": sample.gyro_monotonic,
            "gyro_raw": sample.gyro_raw,
            "gyro_dps": sample.gyro_dps,
            "accel_monotonic": sample.accel_monotonic,
            "accel_raw": sample.accel_raw,
            "accel_g": sample.accel_g,
            "i2c_read_seconds": sample.i2c_read_seconds,
        }
        try:
            self._capture_file.write(
                (json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8")
            )
            self._capture_samples += 1
            self._capture_buffered_samples += 1
            if self._capture_buffered_samples >= self._timing.capture_flush_samples:
                self._capture_file.flush()
                self._capture_buffered_samples = 0
                self._write_capture_status("capturing")
        except (OSError, ValueError) as exc:
            self._capture_error = f"capture_write_failed: {type(exc).__name__}: {exc}"
            self._finalize_capture("error")

    def _finalize_capture(self, state: str, *, error: str | None = None) -> None:
        capture_file = self._capture_file
        capture_path = self._capture_path
        self._capture_file = None
        self._capture_path = None
        error = self._capture_error or error
        digest = None
        try:
            if capture_file is not None:
                capture_file.flush()
                os.fsync(capture_file.fileno())
                capture_file.close()
            if capture_path is not None and capture_path.exists():
                digest = hashlib.sha256(capture_path.read_bytes()).hexdigest()
        except OSError as exc:
            state = "error"
            error = f"capture_finalize_failed: {type(exc).__name__}: {exc}"
        self._write_capture_status(
            state,
            path=str(capture_path) if capture_path else None,
            ended_at_utc=datetime.now(timezone.utc).isoformat(),
            sha256=digest,
            error=error,
        )
        self._capture_run_id = None
        self._capture_session_id = None
        self._capture_samples = 0
        self._capture_buffered_samples = 0
        self._capture_error = None
