"""Session and event lifecycle management."""

from __future__ import annotations

import json
import os
import shutil
import threading
import time
import uuid
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from gimbalctl.sweep.analysis import REPEAT_COUNT, make_sweep_plan
from gimbalctl.sweep.runtime_limits import MIN_FREE_BYTES
from gimbalctl.sweep.runtime_records import SweepRuntimeError, _utc_now, _write_new_json, sha256_file


class SineSweepSessionLifecycleMixin:
    """Session start/stop, state transitions, and event logging."""

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "state": self._state,
                "session_id": self._session_id,
                "seed": self._seed,
                "planned_runs": self._planned_count,
                # completed_runs remains a compatibility alias for attempts that
                # produced a summary; validity is reported separately.
                "completed_runs": self._finished_count,
                "finished_runs": self._finished_count,
                "valid_runs": self._valid_count,
                "invalid_runs": self._invalid_count,
                "failed_runs": self._failed_count,
                "cancelled_runs": self._cancelled_run_count,
                "current_run": dict(self._current) if self._current else None,
                "error": self._error,
                "session_path": str(self._session_dir) if self._session_dir else None,
                "physical_power_controlled_by_experiment": False,
                "post_use_release": dict(self._post_use_release) if self._post_use_release else None,
            }

    def start(self, seed: int) -> dict[str, Any]:
        if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed <= 2**31 - 1:
            raise ValueError("seed must be an integer from 0 to 2^31-1")
        with self._lock:
            if self._state in {"preflight", "calibrating", "running", "stopping"}:
                raise SweepRuntimeError("a sine-matrix session is already active")
            self.experiment_root.mkdir(parents=True, exist_ok=True)
            if shutil.disk_usage(self.experiment_root).free < MIN_FREE_BYTES:
                raise SweepRuntimeError("less than 1 GiB is free in the experiment data volume")
            self._session_id = str(uuid.uuid4())
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            session_dir = self.experiment_root / f"session-{stamp}-{self._session_id}"
            session_dir.mkdir(mode=0o700, parents=False, exist_ok=False)
            self._session_dir = session_dir
            self._seed = seed
            self._planned_count = 96
            self._finished_count = 0
            self._valid_count = 0
            self._invalid_count = 0
            self._failed_count = 0
            self._cancelled_run_count = 0
            self._current = None
            self._error = None
            self._post_use_release = {"state": "pending"}
            self._last_stop_result = None
            self._cancel = threading.Event()
            plan = make_sweep_plan(seed)
            run_ids = [str(uuid.uuid4()) for _ in plan]
            plan_rows = [
                {"index": index + 1, "run_id": run_ids[index], **asdict(cell)}
                for index, cell in enumerate(plan)
            ]
            _write_new_json(session_dir / "plan.json", {
                "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.plan.v1",
                "session_id": self._session_id,
                "seed": seed,
                "planned_runs": plan_rows,
            })
            _write_new_json(session_dir / "session.json", {
                "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.session.v1",
                "session_id": self._session_id,
                "seed": seed,
                "created_at_utc": _utc_now(),
                "status": "preflight",
                "planned_runs": 96,
                "factor_levels": {
                    "amplitude_deg": [5.0, 15.0, 30.0],
                    "omega_rad_s": [0.5, 1.0, 2.0, 4.0],
                    "command_update_rate_hz": [50, 100, 200, 500],
                    "repeats": REPEAT_COUNT,
                },
            })
            self._events = (session_dir / "events.jsonl").open("x", encoding="utf-8", buffering=1)
            self._append_event("session_created", {"seed": seed, "planned_runs": 96})
            self._state = "preflight"
            self._thread = threading.Thread(
                target=self._run_session,
                args=(plan_rows,),
                name="gimbal-sine-matrix",
                daemon=True,
            )
            started_at = time.monotonic()
            active_acquired = False
            try:
                self.set_active(self._session_id)
                active_acquired = True
                self._thread.start()
            except BaseException as exc:
                error = f"{type(exc).__name__}: {exc}"
                if active_acquired:
                    try:
                        self.set_active(None)
                    except Exception as cleanup_exc:  # noqa: BLE001
                        error += f"; control lease cleanup failed: {type(cleanup_exc).__name__}: {cleanup_exc}"
                try:
                    self._append_event("session_start_failed", {"error": error})
                    self._close_events()
                    self._finalize_session(session_dir, "failed", started_at, error=error)
                except Exception as archive_exc:  # noqa: BLE001
                    error += f"; failure archive incomplete: {type(archive_exc).__name__}: {archive_exc}"
                self._set_final_state("failed", error=error)
                raise
            return self.snapshot()

    def cancel(self) -> dict[str, Any]:
        with self._lock:
            if self._state not in {"preflight", "calibrating", "running"}:
                return self.snapshot()
            self._cancel.set()
            self._state = "stopping"
            self._append_event("cancel_requested", {})
            return self.snapshot()

    def close(self, timeout: float = 5.0) -> None:
        self.cancel()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout)

    def _append_event(self, event: str, details: dict[str, Any]) -> None:
        with self._lock:
            if self._events is None:
                return
            line = json.dumps({"timestamp_utc": _utc_now(), "event": event, "details": details}, ensure_ascii=False, allow_nan=False)
            self._events.write(line + "\n")
            self._events.flush()

    def _set_state(self, state: str, *, current: dict[str, Any] | None = None, error: str | None = None) -> None:
        with self._lock:
            self._state = state
            self._current = dict(current) if current else self._current
            self._error = error
            self._append_event("state_changed", {"state": state, "current": current, "error": error})

    def _set_final_state(self, state: str, *, error: str | None = None) -> None:
        """Publish final in-memory state after the archive hash is sealed."""
        with self._lock:
            self._state = state
            self._error = error

    def _best_effort_event(self, event: str, details: dict[str, Any]) -> None:
        try:
            self._append_event(event, details)
        except Exception:  # noqa: BLE001
            pass

    def _close_events(self) -> None:
        with self._lock:
            events = self._events
            self._events = None
            if events is None:
                return
            try:
                events.flush()
                os.fsync(events.fileno())
            finally:
                events.close()

    def _finalize_session(
        self,
        session_dir: Path,
        state: str,
        started_at: float,
        *,
        error: str | None = None,
        post_use_release: dict[str, Any] | None = None,
    ) -> None:
        session_path = session_dir / "session-final.json"
        if session_path.exists():
            return
        files = []
        for path in sorted(session_dir.rglob("*")):
            if not path.is_file() or path.name in {"SHA256SUMS", "session-final.json", "manifest.sha256"}:
                continue
            files.append({
                "path": str(path.relative_to(session_dir)),
                "bytes": path.stat().st_size,
                "sha256": sha256_file(path),
            })
        sums_path = session_dir / "SHA256SUMS"
        with sums_path.open("xb") as output:
            for item in files:
                output.write(f"{item['sha256']}  {item['path']}  {item['bytes']} bytes\n".encode("utf-8"))
            output.flush()
            os.fsync(output.fileno())
        _write_new_json(session_path, {
            "schema": "pan-tilt-gimbal.fixed-frequency-sine-matrix.archive.v1",
            "session_id": self._session_id,
            "seed": self._seed,
            "state": state,
            "error": error,
            "created_at_utc": _utc_now(),
            "elapsed_seconds": time.monotonic() - started_at,
            "completed_runs": self._finished_count,
            "finished_runs": self._finished_count,
            "valid_runs": self._valid_count,
            "invalid_runs": self._invalid_count,
            "failed_runs": self._failed_count,
            "cancelled_runs": self._cancelled_run_count,
            "planned_runs": self._planned_count,
            "files": files,
            "sha256sums_sha256": sha256_file(sums_path),
            "post_use_release": post_use_release,
        })
        (session_dir / "manifest.sha256").write_text(
            f"{sha256_file(session_path)}  session-final.json\n",
            encoding="utf-8",
        )
        with (session_dir / "manifest.sha256").open("rb") as output:
            os.fsync(output.fileno())
