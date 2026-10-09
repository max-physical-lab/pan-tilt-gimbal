"""Bounded, observable runtime for a Pan-axis sine-tracking matrix.

The caller supplies the existing API process as the sole CAN owner and the
read-only IMU observer as the sole I2C owner. This runtime never controls
GPIO17, never zeroes an encoder, and never retries a failed non-zero CAN write.
"""

from __future__ import annotations

import os
import sys
import threading
from pathlib import Path
from typing import Any, Callable

from gimbalctl.sweep.runtime_cells import SineSweepCellExecutionMixin
from gimbalctl.sweep.runtime_health import SineSweepHealthMonitoringMixin
from gimbalctl.sweep.runtime_motion import SineSweepMotionControlMixin
from gimbalctl.sweep.runtime_records import sha256_file
from gimbalctl.sweep.runtime_run import SineSweepRunExecutionMixin
from gimbalctl.sweep.runtime_session import SineSweepSessionLifecycleMixin
from gimbalctl.sweep.runtime_setup import SineSweepSetupCalibrationMixin


# Every module the runtime class is assembled from; the software fingerprint hashes them all.
RUNTIME_PARTS = (
    "runtime_cells",
    "runtime_health",
    "runtime_limits",
    "runtime_motion",
    "runtime_records",
    "runtime_run",
    "runtime_session",
    "runtime_setup",
    "runtime_signal",
)

class SineSweepRuntime(
    SineSweepHealthMonitoringMixin,
    SineSweepMotionControlMixin,
    SineSweepSetupCalibrationMixin,
    SineSweepCellExecutionMixin,
    SineSweepSessionLifecycleMixin,
    SineSweepRunExecutionMixin,
):
    """Run pilot calibration then the randomized 96-cell fixed-frequency matrix."""

    def __init__(
        self,
        *,
        experiment_root: Path,
        preflight: Callable[[], dict[str, Any]],
        monitor: Callable[[], dict[str, Any]],
        read_encoder: Callable[[str], dict[str, Any]],
        send_speed: Callable[[str, int, int], dict[str, Any]],
        send_position: Callable[[str, int, int, int], dict[str, Any]],
        renew_lease: Callable[[str, int | None], None],
        set_active: Callable[[str | None], None],
        relax_after_use: Callable[[str, dict[str, Any]], dict[str, Any]],
        imu_capture: Callable[[str, str, str, dict[str, Any]], dict[str, Any]],
    ) -> None:
        self.experiment_root = experiment_root
        self.preflight = preflight
        self.monitor = monitor
        self.read_encoder = read_encoder
        self.send_speed = send_speed
        self.send_position = send_position
        self.renew_lease = renew_lease
        self.set_active = set_active
        self.relax_after_use = relax_after_use
        self.imu_capture = imu_capture
        repo_root = Path(__file__).resolve().parents[3]
        source_files = {
            "sweep/runtime.py": Path(__file__).resolve(),
            "sweep/analysis.py": Path(__file__).with_name("analysis.py"),
            **{f"sweep/{part}.py": Path(__file__).with_name(f"{part}.py") for part in RUNTIME_PARTS},
            "gimbal_control_api.py": repo_root / "tools" / "gimbal_control_api.py",
            "gimbal_imu_observer.py": repo_root / "tools" / "gimbal_imu_observer.py",
        }
        self._software_fingerprint = {
            "python_version": sys.version.split()[0],
            "build_revision": os.environ.get("PAN_TILT_GIMBAL_BUILD_REVISION"),
            "source_sha256": {
                name: sha256_file(path) for name, path in source_files.items() if path.is_file()
            },
        }
        self._lock = threading.RLock()
        self._state = "idle"
        self._session_id: str | None = None
        self._session_dir: Path | None = None
        self._seed: int | None = None
        self._planned_count = 0
        self._finished_count = 0
        self._valid_count = 0
        self._invalid_count = 0
        self._failed_count = 0
        self._cancelled_run_count = 0
        self._current: dict[str, Any] | None = None
        self._error: str | None = None
        self._post_use_release: dict[str, Any] | None = None
        self._last_stop_result: dict[str, Any] | None = None
        self._cancel = threading.Event()
        self._active_motion_mode: str | None = None
        self._thread: threading.Thread | None = None
        self._events = None
