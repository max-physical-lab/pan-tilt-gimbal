#!/usr/bin/env python3
"""Read-only Lyra runtime inventory used by the release status command."""

from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import selectors
import socket
import subprocess
import time
from typing import Any
from urllib.request import Request, urlopen


SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")
STARTUP_JOURNAL_MAX_BYTES = 16 * 1024
STARTUP_JOURNAL_TIMEOUT_SECONDS = 1.5
GPIO17_READBACK_MAX_BYTES = 512
GPIO17_READBACK_TIMEOUT_SECONDS = 1.0
IMU_MIN_SAMPLE_RATE_HZ = 45.0
IMU_MAX_SAMPLE_RATE_HZ = 58.0
# Acceptance band per delivery rate the observer reports in `rate.stream_hz`: the historical 52 Hz
# band, and +-15% around the measured clock (nominal * 1.0133) for the faster rates. Mirrors
# gimbalctl.hardware.imu_timing (a test keeps the two equal); no status means the 52 Hz contract.
IMU_STREAM_BANDS = {
    52: (IMU_MIN_SAMPLE_RATE_HZ, IMU_MAX_SAMPLE_RATE_HZ),
    **{hz: (nominal * 1.0133 * 0.85, nominal * 1.0133 * 1.15)
       for hz, nominal in ((104, 104.1667), (208, 208.3333), (416, 416.6667))},
}
IMU_MAX_SAMPLE_AGE_SECONDS = 0.15
IMU_MAX_STATUS_AGE_SECONDS = 2.5
COMPONENTS: dict[str, dict[str, Any]] = {
    "tailnet-panel": {
        "unit": "pan-tilt-gimbal-panel.service",
        "current": "/opt/pan-tilt-gimbal-panel/current",
        "record_root": "/var/lib/pan-tilt-gimbal-panel/releases",
        "artifact_root": "/opt/pan-tilt-gimbal-panel/releases",
        "artifacts": (
            "tools/gimbal_panel.py",
            "web/cooling/control.mjs",
            "web/cooling/curve.mjs",
            "web/cooling/live.mjs",
            "web/cooling/model.mjs",
            "web/cooling/page.mjs",
            "web/cooling/readouts.mjs",
            "web/core/api.mjs",
            "web/core/control-api.mjs",
            "web/core/control-client.mjs",
            "web/core/poll.mjs",
            "web/core/store.mjs",
            "web/core/stream.mjs",
            "web/host-cooling.html",
            "web/motor-cooling.html",
            "web/motor.html",
            "web/motor/axis-card.mjs",
            "web/motor/camera.mjs",
            "web/motor/can-health.mjs",
            "web/motor/can-panel.mjs",
            "web/motor/derive.mjs",
            "web/motor/diagnose.mjs",
            "web/motor/interlocks.mjs",
            "web/motor/limits-panel.mjs",
            "web/motor/mode.mjs",
            "web/motor/model.mjs",
            "web/motor/motor.css",
            "web/motor/page.mjs",
            "web/motor/pose-controls.mjs",
            "web/motor/pose-gates.mjs",
            "web/motor/pose-panel.mjs",
            "web/motor/pose.mjs",
            "web/motor/power-bar.mjs",
            "web/motor/snapshot.mjs",
            "web/motor/speed-math.mjs",
            "web/motor/speed.mjs",
            "web/motor/stop-requests.mjs",
            "web/motor/stop.mjs",
            "web/motor/trajectory-charts.mjs",
            "web/motor/trajectory-model.mjs",
            "web/sensors.html",
            "web/sensors/clock.mjs",
            "web/sensors/imu-panel.mjs",
            "web/sensors/page.mjs",
            "web/sensors/power-panel.mjs",
            "web/sensors/rate-controls.mjs",
            "web/sensors/sensors.css",
            "web/sensors/source.mjs",
            "web/shell.css",
            "web/shell.mjs",
            "web/system.html",
            "web/system/display-card.mjs",
            "web/system/display-mirror.mjs",
            "web/system/events-card.mjs",
            "web/system/health-card.mjs",
            "web/system/labels.mjs",
            "web/system/link-card.mjs",
            "web/system/model.mjs",
            "web/system/power-card.mjs",
            "web/system/page.mjs",
            "web/system/releases-card.mjs",
            "web/system/system.css",
            "web/system/verdict.mjs",
            "web/ui/chart.mjs",
            "web/ui/controls.mjs",
            "web/ui/decimate.mjs",
            "web/ui/dom.mjs",
            "web/ui/format.mjs",
            "web/ui/legend.mjs",
            "web/ui/live-chart.mjs",
            "web/ui/ring.mjs",
            "web/ui/tile.mjs",
            "src/gimbalctl/panel/imu_stream.py",
            "src/gimbalctl/panel/web_assets.py",
            "src/gimbalctl/service/release_identity.py",
            "src/gimbalctl/__init__.py",
            "src/gimbalctl/panel/__init__.py",
            "src/gimbalctl/service/__init__.py",
            "tools/release/deploy_tailnet_panel.py",
            "deploy/units/pan-tilt-gimbal-panel.service",
        ),
        "health_url": "http://127.0.0.1:8787/api/diagnostics/local-release",
        "health_kind": "panel",
    },
    "gimbal-control-runtime": {
        "unit": "pan-tilt-gimbal-api.service",
        "current": "/home/chenliangyu/pan-tilt-gimbal/current",
        "manifest_root": "/var/lib/pan-tilt-gimbal-control/releases",
        "artifact_root": "/home/chenliangyu/pan-tilt-gimbal/releases",
        "artifacts": (
            "src/gimbalctl/__init__.py",
            "src/gimbalctl/can/__init__.py",
            "src/gimbalctl/encoder/__init__.py",
            "src/gimbalctl/hardware/__init__.py",
            "src/gimbalctl/motion/__init__.py",
            "src/gimbalctl/motion/studies/__init__.py",
            "src/gimbalctl/phase1/__init__.py",
            "src/gimbalctl/phase1/archive/__init__.py",
            "src/gimbalctl/phase1/candidate/__init__.py",
            "src/gimbalctl/phase1/encoder/__init__.py",
            "src/gimbalctl/phase1/evidence/__init__.py",
            "src/gimbalctl/phase1/rate/__init__.py",
            "src/gimbalctl/service/__init__.py",
            "src/gimbalctl/sweep/__init__.py",
            "tools/control_runtime/__init__.py",
            "tools/phase1_api/__init__.py",
            "src/gimbalctl/motion/axis_calibration.py",
            "src/gimbalctl/motion/speed_units.py",
            "src/gimbalctl/can/owner_runtime.py",
            "src/gimbalctl/can/rx_dispatcher.py",
            "src/gimbalctl/can/tx_scheduler.py",
            "src/gimbalctl/encoder/feedback.py",
            "src/gimbalctl/encoder/feedback_models.py",
            "src/gimbalctl/encoder/feedback_polling.py",
            "src/gimbalctl/encoder/feedback_auto_return.py",
            "src/gimbalctl/encoder/velocity.py",
            "src/gimbalctl/can/bus.py",
            "src/gimbalctl/can/errors.py",
            "src/gimbalctl/can/clock.py",
            "src/gimbalctl/can/frames.py",
            "src/gimbalctl/can/codec.py",
            "src/gimbalctl/can/bus_io.py",
            "src/gimbalctl/can/bus_readers.py",
            "src/gimbalctl/can/bus_commands.py",
            "src/gimbalctl/sweep/analysis.py",
            "src/gimbalctl/sweep/runtime.py",
            "src/gimbalctl/sweep/runtime_limits.py",
            "src/gimbalctl/sweep/runtime_records.py",
            "src/gimbalctl/sweep/runtime_signal.py",
            "src/gimbalctl/sweep/runtime_health.py",
            "src/gimbalctl/sweep/runtime_motion.py",
            "src/gimbalctl/sweep/runtime_setup.py",
            "src/gimbalctl/sweep/runtime_cells.py",
            "src/gimbalctl/sweep/runtime_session.py",
            "src/gimbalctl/sweep/runtime_run.py",
            "src/gimbalctl/hardware/gpio.py",
            "src/gimbalctl/motion/axis_planner.py",
            "src/gimbalctl/motion/coordinated_planner.py",
            "src/gimbalctl/motion/coordinated_path_planning.py",
            "src/gimbalctl/motion/axis_position_state.py",
            "src/gimbalctl/motion/profiles.py",
            "src/gimbalctl/motion/value_types.py",
            "src/gimbalctl/motion/runtime.py",
            "src/gimbalctl/motion/runtime_model.py",
            "src/gimbalctl/motion/runtime_configuration.py",
            "src/gimbalctl/motion/runtime_references.py",
            "src/gimbalctl/motion/runtime_execution.py",
            "src/gimbalctl/motion/runtime_feedback_cycles.py",
            "src/gimbalctl/motion/runtime_telemetry.py",
            "src/gimbalctl/motion/runtime_diagnostics.py",
            "src/gimbalctl/motion/feedback_cycle.py",
            "src/gimbalctl/motion/feedback_cycle_capture.py",
            "src/gimbalctl/motion/axis_profiles.py",
            "src/gimbalctl/motion/position_feedback.py",
            "src/gimbalctl/motion/position_coordinates.py",
            "src/gimbalctl/motion/position_controller.py",
            "src/gimbalctl/motion/snapshot.py",
            "src/gimbalctl/motion/send_trace.py",
            "src/gimbalctl/motion/coordinated_retarget.py",
            "src/gimbalctl/motion/operator_path.py",
            "src/gimbalctl/motion/pointing_geometry.py",
            "src/gimbalctl/motion/trajectory_polynomial.py",
            "src/gimbalctl/motion/f5_feedforward.py",
            "src/gimbalctl/can/f5_pacer.py",
            "src/gimbalctl/can/f5_pacer_constants.py",
            "src/gimbalctl/can/f5_pacer_protocol.py",
            "src/gimbalctl/can/f5_pacer_core.py",
            "src/gimbalctl/can/f5_pacer_runner.py",
            "src/gimbalctl/can/f5_pacer_stream.py",
            "src/gimbalctl/service/status_response_cache.py",
            "src/gimbalctl/motion/studies/speed_ladder_archive.py",
            "src/gimbalctl/motion/studies/duration_archive.py",
            "src/gimbalctl/service/mutation_idempotency.py",
            "src/gimbalctl/service/release_identity.py",
            "src/gimbalctl/phase1/archive/store.py",
            "src/gimbalctl/phase1/archive/reader.py",
            "src/gimbalctl/phase1/archive/sealing.py",
            "src/gimbalctl/phase1/archive/verification.py",
            "src/gimbalctl/phase1/capture_session.py",
            "src/gimbalctl/phase1/encoder/capture.py",
            "src/gimbalctl/phase1/encoder/evidence.py",
            "src/gimbalctl/phase1/evidence/session.py",
            "src/gimbalctl/phase1/archive/evidence.py",
            "src/gimbalctl/phase1/archive/evidence_schema.py",
            "src/gimbalctl/phase1/evidence/window.py",
            "src/gimbalctl/phase1/evidence/reducer.py",
            "src/gimbalctl/phase1/motion_acceptance.py",
            "src/gimbalctl/phase1/rate/qualification.py",
            "src/gimbalctl/phase1/rate/workflow.py",
            "src/gimbalctl/phase1/path.py",
            "src/gimbalctl/phase1/search_policy.py",
            "src/gimbalctl/phase1/validation.py",
            "src/gimbalctl/phase1/session_ports.py",
            "src/gimbalctl/phase1/session_recorder.py",
            "src/gimbalctl/phase1/candidate/session.py",
            "src/gimbalctl/phase1/candidate/control.py",
            "src/gimbalctl/can/owner_control.py",
            "src/gimbalctl/phase1/control.py",
            "src/gimbalctl/phase1/coordinator.py",
            "src/gimbalctl/phase1/coordinator_contracts.py",
            "src/gimbalctl/phase1/tref_search.py",
            "src/gimbalctl/phase1/application.py",
            "src/gimbalctl/encoder/stationary_capture.py",
            "src/gimbalctl/encoder/stationary_preflight_evidence.py",
            "src/gimbalctl/encoder/stationary_preflight_probe.py",
            "src/gimbalctl/encoder/auto_return_capture.py",
            "tools/control_runtime/can_bus_session.py",
            "tools/control_runtime/encoder_capture_coordinator.py",
            "tools/control_runtime/encoder_poll_grid.py",
            "tools/control_runtime/speed_lease_registry.py",
            "tools/control_runtime/position_control_service.py",
            "tools/control_runtime/position_command_writer.py",
            "tools/control_runtime/motor_power_service.py",
            "tools/control_runtime/control_event_journal.py",
            "tools/control_runtime/speed_motion_trace.py",
            "tools/gimbal_control_api.py",
            "tools/control_runtime/state_constants.py",
            "tools/control_runtime/state_helpers.py",
            "tools/control_runtime/state_diagnostics.py",
            "tools/control_runtime/state_speed_commands.py",
            "tools/control_runtime/state_speed_safety.py",
            "tools/control_runtime/state_motion_loop.py",
            "tools/control_runtime/state_position_reference.py",
            "tools/control_runtime/state_power.py",
            "tools/control_runtime/state_can_transport.py",
            "tools/control_runtime/state_experiment_capture.py",
            "tools/control_runtime/state_stationary_capture.py",
            "tools/control_runtime/state_f5_stream.py",
            "tools/control_runtime/state_status_health.py",
            "tools/control_runtime/state_shutdown.py",
            "tools/control_runtime/state_motor_status.py",
            "tools/control_runtime/encoder_auto_return_capture_routes.py",
            "tools/phase1_api/candidate_routes.py",
            "tools/phase1_api/candidate_api_adapter.py",
            "tools/control_runtime/monolithic_can_owner_adapter.py",
            "tools/phase1_api/study_api_adapter.py",
            "tools/phase1_api/study_service.py",
            "tools/phase1_api/study_routes.py",
            "tools/phase1_api/rate_trial_port.py",
            "tools/phase1_api/rate_trial_operation.py",
            "tools/phase1_api/study_candidate_port.py",
            "tools/phase1_api/candidate_service.py",
            "tools/phase1_api/candidate_operation.py",
            "tools/phase1_api/candidate_feedback.py",
            "tools/phase1_api/candidate_cleanup.py",
            "tools/phase1_api/candidate_capture.py",
            "tools/control_runtime/motion_trace_capture.py",
            "tools/phase1_api/candidate_window.py",
            "tools/phase1_api/candidate_evidence.py",
            "tools/control_runtime/encoder_poll_capture_routes.py",
            "tools/gimbal_camera_host.py",
        ),
        "health_url": "http://100.99.30.38:8765/api/status",
        "health_kind": "api",
    },
    "imu-observer": {
        "unit": "pan-tilt-gimbal-imu-observer.service",
        "current": "/opt/pan-tilt-gimbal-imu-observer/current",
        "manifest_root": "/opt/pan-tilt-gimbal-imu-observer/releases",
        "artifact_root": "/opt/pan-tilt-gimbal-imu-observer/releases",
        "artifacts": (
            "src/gimbalctl/__init__.py",
            "src/gimbalctl/hardware/__init__.py",
            "src/gimbalctl/service/__init__.py",
            "src/gimbalctl/motion/axis_calibration.py",
            "src/gimbalctl/hardware/i2c_budget.py", "src/gimbalctl/hardware/imu.py",
            "src/gimbalctl/hardware/imu_fifo.py", "src/gimbalctl/hardware/imu_stream.py",
            "src/gimbalctl/hardware/imu_timing.py", "src/gimbalctl/hardware/sensor_history.py",
            "src/gimbalctl/service/release_identity.py",
            "tools/gimbal_imu_observer.py",
            "tools/imu_observer/__init__.py",
            "tools/imu_observer/capture.py",
            "tools/imu_observer/config.py",
            "tools/imu_observer/i2c_driver.py",
            "tools/imu_observer/observation_support.py", "tools/imu_observer/sampling.py",
            "tools/release/deploy_imu_observer.py",
            "deploy/units/pan-tilt-gimbal-imu-observer-release.conf",
        ),
        "status_file": "/run/pan-tilt-gimbal-imu-observer/status.json",
        "health_kind": "imu",
    },
    "fan-control": {
        "unit": "pan-tilt-gimbal-fan-api.service",
        "current": "/opt/pan-tilt-gimbal-fan-api/current",
        "record_root": "/var/lib/pan-tilt-gimbal-fan-api/release-history",
        "artifact_root": "/opt/pan-tilt-gimbal-fan-api/releases",
        "artifacts": (
            "src/gimbalctl/__init__.py",
            "src/gimbalctl/hardware/__init__.py",
            "src/gimbalctl/service/__init__.py",
            "src/gimbalctl/hardware/cooling_api.py",
            "src/gimbalctl/hardware/fan.py",
            "src/gimbalctl/hardware/fan_constants.py",
            "src/gimbalctl/hardware/fan_outputs.py",
            "src/gimbalctl/hardware/fan_loop.py",
            "src/gimbalctl/hardware/fan_power.py",
            "src/gimbalctl/hardware/fan_sensors.py",
            "src/gimbalctl/hardware/fan_pins.py",
            "src/gimbalctl/hardware/i2c_budget.py",
            "src/gimbalctl/hardware/power_monitor.py",
            "src/gimbalctl/hardware/sensor_history.py",
            "src/gimbalctl/hardware/gpio.py",
            "src/gimbalctl/service/release_identity.py",
            "tools/gimbal_fan_api.py",
            "tools/gimbal_fan_failsafe.py",
            "tools/release/deploy_fan_api.py",
            "deploy/units/pan-tilt-gimbal-fan-api.service",
            "deploy/config/gimbal-nidec-pwm-overlay.dts",
            "deploy/config/fan-pins.json",
            "deploy/config/power-monitor.json",
        ),
        "health_kind": "fan",
    },
    "camera-stream": {
        "unit": "pan-tilt-gimbal-camera.service",
        "record_file": "/var/lib/pan-tilt-gimbal-camera-stream/current-release.json",
        "artifact_paths": {
            "deploy/units/pan-tilt-gimbal-camera.service": "/etc/systemd/system/pan-tilt-gimbal-camera.service",
            "deploy/config/pan-tilt-gimbal-camera-mediamtx.yml": "/etc/pan-tilt-gimbal/mediamtx-camera.yml",
            "tools/gimbal_camera_stream_supervisor.py": "/usr/local/libexec/pan-tilt-gimbal-camera-stream-supervisor.py",
        },
        "artifacts": (
            "deploy/units/pan-tilt-gimbal-camera.service",
            "deploy/config/pan-tilt-gimbal-camera-mediamtx.yml",
            "tools/gimbal_camera_stream_supervisor.py",
        ),
        "health_kind": "camera",
    },
    "tft-status": {
        # Artifacts vary per release: the sealed record names its own file set, so none are listed here.
        "unit": "pan-tilt-gimbal-tft-display.service",
        "record_root": "/var/lib/pan-tilt-gimbal-tft-status",
        "artifact_root": "/opt/pan-tilt-gimbal-tft-display/releases",
        "status_file": "/run/pan-tilt-gimbal-tft-display/status.json",
        "renderer_path": "tools/gimbal_tft_display.py",
        "artifacts": (),
        "health_kind": "tft",
    },
}
TFT_MAX_STATUS_AGE_SECONDS = 10.0


def _canonical(value: Any) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


def _digest_record(record: dict[str, Any], field: str) -> bool:
    supplied = record.get(field)
    if not isinstance(supplied, str) or not SHA256_RE.fullmatch(supplied):
        return False
    unsigned = {key: item for key, item in record.items() if key != field}
    return hashlib.sha256(_canonical(unsigned)).hexdigest() == supplied


def _read_protected_json(path: Path) -> tuple[dict[str, Any] | None, str | None]:
    try:
        info = path.lstat()
        if not path.is_file() or path.is_symlink() or info.st_uid != 0 or info.st_nlink != 1 or info.st_mode & 0o022:
            return None, "record ownership or permissions are unsafe"
        value = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None, "release record is absent"
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as error:
        return None, f"release record cannot be read: {type(error).__name__}"
    return (value, None) if isinstance(value, dict) else (None, "release record is not an object")


def _run(args: list[str], timeout: float = 4.0) -> tuple[int, str]:
    try:
        result = subprocess.run(args, capture_output=True, timeout=timeout, check=False)
    except (OSError, subprocess.TimeoutExpired):
        return 127, ""
    return result.returncode, result.stdout.decode("utf-8", "replace").strip()


def _unit(unit: str) -> dict[str, str]:
    keys = (
        "LoadState", "ActiveState", "SubState", "MainPID", "UnitFileState", "ExecStart",
        "ActiveEnterTimestamp", "Result", "ExecMainStatus",
    )
    code, output = _run(["systemctl", "show", unit, *(arg for key in keys for arg in ("-p", key)), "--no-pager"])
    values = dict(line.split("=", 1) for line in output.splitlines() if "=" in line) if code == 0 else {}
    return {key: values.get(key, "unknown") for key in keys}


def _startup_journal(unit: str) -> dict[str, Any]:
    """Read a bounded tail for startup failures without buffering arbitrary journal output."""
    command = [
        "journalctl", "--unit", unit, "--lines=80", "--no-pager", "--output=short-iso-precise",
    ]
    try:
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    except OSError as error:
        return {
            "status": "unavailable", "unit": unit, "lines_requested": 80,
            "max_bytes": STARTUP_JOURNAL_MAX_BYTES, "text": type(error).__name__,
        }

    assert process.stdout is not None
    output = bytearray()
    timed_out = False
    truncated = False
    deadline = time.monotonic() + STARTUP_JOURNAL_TIMEOUT_SECONDS
    selector = selectors.DefaultSelector()
    try:
        selector.register(process.stdout, selectors.EVENT_READ)
        while len(output) <= STARTUP_JOURNAL_MAX_BYTES:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                timed_out = process.poll() is None
                break
            if not selector.select(remaining):
                timed_out = process.poll() is None
                break
            chunk = os.read(process.stdout.fileno(), min(4096, STARTUP_JOURNAL_MAX_BYTES + 1 - len(output)))
            if not chunk:
                break
            output.extend(chunk)
        if len(output) > STARTUP_JOURNAL_MAX_BYTES:
            truncated = True
            del output[STARTUP_JOURNAL_MAX_BYTES:]
    finally:
        selector.close()
        if process.poll() is None:
            process.terminate()
        try:
            process.wait(timeout=0.1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=0.1)
        process.stdout.close()

    if timed_out:
        status = "timeout"
    elif truncated:
        status = "truncated"
    elif process.returncode == 0:
        status = "ok"
    else:
        status = "unavailable"
    return {
        "status": status,
        "unit": unit,
        "lines_requested": 80,
        "max_bytes": STARTUP_JOURNAL_MAX_BYTES,
        "text": output.decode("utf-8", "replace"),
    }


def _startup_diagnostic(component: str, unit: dict[str, str]) -> dict[str, Any] | None:
    if component == "gimbal-control-runtime" and unit["ActiveState"] in {"inactive", "failed"}:
        return {
            "journal": _startup_journal(COMPONENTS[component]["unit"]),
            "gpio17_physical_readback": _gpio17_physical_readback(),
        }
    return None


def _gpio17_physical_readback() -> dict[str, Any]:
    """Read GPIO17's physical pin state with the fixed, read-only pinctrl query."""
    command = ["pinctrl", "get", "17"]
    try:
        completed = subprocess.run(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=GPIO17_READBACK_TIMEOUT_SECONDS,
            check=False,
        )
        raw = completed.stdout[:GPIO17_READBACK_MAX_BYTES]
        truncated = len(completed.stdout) > GPIO17_READBACK_MAX_BYTES
        status = "truncated" if truncated else "ok" if completed.returncode == 0 else "unavailable"
    except subprocess.TimeoutExpired as error:
        stdout = error.stdout or b""
        raw = stdout[:GPIO17_READBACK_MAX_BYTES]
        truncated = len(stdout) > GPIO17_READBACK_MAX_BYTES
        status = "timeout"
    except OSError as error:
        raw = type(error).__name__.encode("ascii", "replace")[:GPIO17_READBACK_MAX_BYTES]
        truncated = False
        status = "unavailable"

    text = raw.decode("utf-8", "replace")
    low = bool(re.search(r"(?<![A-Za-z0-9_])(?:lo|dl)(?![A-Za-z0-9_])", text, re.IGNORECASE))
    high = bool(re.search(r"(?<![A-Za-z0-9_])(?:hi|dh)(?![A-Za-z0-9_])", text, re.IGNORECASE))
    level = "low" if status == "ok" and low and not high else "high" if status == "ok" and high and not low else "unknown"
    return {
        "command": command,
        "status": status,
        "parsed_level": level,
        "raw_output": text,
        "max_bytes": GPIO17_READBACK_MAX_BYTES,
        "truncated": truncated,
    }


def _process(pid_text: str) -> dict[str, Any]:
    if not pid_text.isdecimal() or pid_text == "0":
        return {"pid": None, "started_at": None, "exe": None, "cmdline": [], "release_id": None, "artifact_manifest": None}
    pid = int(pid_text)
    base = Path("/proc") / str(pid)
    try:
        fields = (base / "stat").read_text(encoding="ascii").rsplit(")", 1)[1].split()
        start_ticks = int(fields[19])
        uptime = float(Path("/proc/uptime").read_text(encoding="ascii").split()[0])
        started = datetime.fromtimestamp(time.time() - uptime + start_ticks / os.sysconf("SC_CLK_TCK"), timezone.utc)
        cmdline = [item.decode("utf-8", "replace") for item in (base / "cmdline").read_bytes().split(b"\0") if item]
        environment = {}
        for item in (base / "environ").read_bytes().split(b"\0"):
            name, sep, value = item.partition(b"=")
            if sep and name in {b"GIMBAL_RELEASE_ID", b"GIMBAL_RELEASE_ARTIFACTS_FILE"}:
                environment[name.decode()] = value.decode("utf-8", "replace")
        try:
            exe = os.readlink(base / "exe")
        except OSError:
            exe = None
        return {
            "pid": pid,
            "started_at": started.isoformat(timespec="seconds").replace("+00:00", "Z"),
            "exe": exe,
            "cmdline": cmdline,
            "release_id": environment.get("GIMBAL_RELEASE_ID"),
            "artifact_manifest": environment.get("GIMBAL_RELEASE_ARTIFACTS_FILE"),
        }
    except (OSError, IndexError, ValueError, ZeroDivisionError):
        return {"pid": pid, "started_at": None, "exe": None, "cmdline": [], "release_id": None, "artifact_manifest": None}


def _http_json(url: str) -> dict[str, Any]:
    try:
        request = Request(url, headers={"Cache-Control": "no-cache", "Connection": "close"})
        with urlopen(request, timeout=2.0) as response:
            body = json.load(response)
        return body if isinstance(body, dict) else {}
    except Exception:
        return {}


def _release_id(component: str, source_commit: str, hashes: dict[str, str]) -> str | None:
    paths = COMPONENTS[component]["artifacts"]
    if not COMMIT_RE.fullmatch(source_commit) or set(hashes) != set(paths):
        return None
    digest = hashlib.sha256()
    digest.update(f"source_commit={source_commit}\n".encode())
    for path in paths:
        value = hashes[path]
        if not SHA256_RE.fullmatch(value):
            return None
        digest.update(f"{path}={value}\n".encode())
    return digest.hexdigest()


def _artifact_hashes(record: dict[str, Any], component: str, current_target: Path | None) -> dict[str, str]:
    direct = record.get("artifact_hashes")
    if isinstance(direct, dict):
        return {str(path): str(digest) for path, digest in direct.items() if isinstance(path, str) and isinstance(digest, str)}
    values = record.get("artifacts")
    if not isinstance(values, dict):
        return {}
    output: dict[str, str] = {}
    for raw_path, digest in values.items():
        if not isinstance(raw_path, str) or not isinstance(digest, str):
            continue
        if current_target is not None:
            try:
                relative = Path(raw_path).relative_to(current_target).as_posix()
                if relative in COMPONENTS[component]["artifacts"]:
                    output[relative] = digest
                    continue
            except ValueError:
                pass
        for relative, absolute in COMPONENTS[component].get("artifact_paths", {}).items():
            if raw_path == absolute:
                output[relative] = digest
                break
    return output


def _read_manifest(component: str, current_target: Path | None, process: dict[str, Any]) -> tuple[dict[str, Any] | None, str | None]:
    path_text = process.get("artifact_manifest")
    if isinstance(path_text, str):
        path = Path(path_text)
    elif current_target is not None:
        path = current_target / "runtime-artifacts.json"
    else:
        path = None
    if path is None:
        return None, "runtime artifact manifest path is unavailable"
    record, error = _read_protected_json(path)
    if record is None:
        return None, error
    if record.get("component") != component or not isinstance(record.get("release_id"), str):
        return None, "runtime artifact manifest component or release id does not match"
    if record.get("manifest_sha256") is not None and not _digest_record(record, "manifest_sha256"):
        return None, "runtime artifact manifest digest is invalid"
    return record, None


def _read_deployment_record(component: str, release_id: str | None) -> tuple[dict[str, Any] | None, str | None]:
    config = COMPONENTS[component]
    if component == "tailnet-panel" and release_id:
        return _read_protected_json(Path(config["record_root"]) / f"{release_id}.json")
    if component in {"fan-control", "tft-status"} and release_id:
        return _read_protected_json(Path(config["record_root"]) / f"{release_id}.json")
    if component == "camera-stream":
        return _read_protected_json(Path(config["record_file"]))
    return None, "legacy deployment record not persisted for this component"


def _camera_backup_record(installed_hashes: dict[str, str]) -> tuple[dict[str, Any] | None, str | None]:
    backup_root = Path("/var/backups/pan-tilt-gimbal-camera-stream")
    config = COMPONENTS["camera-stream"]
    matches: dict[str, dict[str, Any]] = {}
    try:
        directories = tuple(backup_root.iterdir())
    except OSError:
        return None, "camera deployment history is unavailable"
    for directory in directories:
        if directory.is_symlink() or not directory.is_dir():
            continue
        record, _error = _read_protected_json(directory / "state.json")
        if not record or not _digest_record(record, "record_sha256"):
            continue
        hashes = record.get("artifact_hashes")
        if not isinstance(hashes, dict):
            hashes = {}
            deployed = record.get("deployed_hashes")
            if isinstance(deployed, dict):
                for relative, absolute in config["artifact_paths"].items():
                    if absolute in deployed:
                        hashes[relative] = deployed[absolute]
        if hashes == installed_hashes and isinstance(record.get("release_id"), str):
            record["artifact_hashes"] = hashes
            matches[record["release_id"]] = record
    if len(matches) == 1:
        return next(iter(matches.values())), None
    if len(matches) > 1:
        return None, "multiple sealed camera releases match the installed file set"
    return None, "no sealed camera release matches all installed artifact hashes"


def _health(component: str, unit: dict[str, str]) -> dict[str, Any]:
    if unit["ActiveState"] != "active":
        return {"healthy": None, "status": "not-running"}
    kind = COMPONENTS[component]["health_kind"]
    if kind == "panel":
        identity = _http_json(COMPONENTS[component]["health_url"])
        page_ok = _http_json("http://127.0.0.1:8787/api/status").get("status") == "ok"
        healthy = identity.get("status") == "ok" and page_ok
        return {"healthy": healthy, "status": "ok" if healthy else "failed"}
    if kind == "api":
        api = _http_json(COMPONENTS[component]["health_url"])
        healthy = api.get("status") == "ok"
        return {"healthy": healthy, "status": api.get("status", "unreachable")}
    if kind == "fan":
        board = _http_json("http://100.99.30.38:8766/api/fan/status")
        nidec = _http_json("http://100.99.30.38:8766/api/nidec-fan/status")
        healthy = board.get("status") == "ok" and nidec.get("status") == "ok"
        return {
            "healthy": healthy,
            "status": "ok" if healthy else "failed",
            "pi_fan": board.get("fan") if isinstance(board.get("fan"), dict) else {},
            "nidec_fans": nidec.get("fan") if isinstance(nidec.get("fan"), dict) else {},
        }
    if kind == "imu":
        try:
            status = json.loads(Path(COMPONENTS[component]["status_file"]).read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError, json.JSONDecodeError):
            status = {}
        if not isinstance(status, dict):
            status = {}
        state = status.get("state")
        latest = status.get("latest")
        metrics = latest.get("metrics") if isinstance(latest, dict) else None
        metrics = metrics if isinstance(metrics, dict) else {}
        gyro_rate = metrics.get("gyro_sample_rate_hz")
        accel_rate = metrics.get("accel_sample_rate_hz")
        sample_age = status.get("sample_age_seconds")
        status_monotonic = status.get("status_monotonic")
        now = time.monotonic()
        status_age = (
            now - status_monotonic
            if isinstance(status_monotonic, (int, float))
            and not isinstance(status_monotonic, bool)
            and math.isfinite(status_monotonic)
            else float("inf")
        )
        rate = status.get("rate")
        stream_hz = rate.get("stream_hz") if isinstance(rate, dict) else None
        band_low, band_high = IMU_STREAM_BANDS.get(stream_hz if type(stream_hz) is int else 52, IMU_STREAM_BANDS[52])
        fresh = (
            state == "sampling_52hz"
            and isinstance(sample_age, (int, float))
            and not isinstance(sample_age, bool)
            and math.isfinite(sample_age)
            and 0 <= sample_age <= IMU_MAX_SAMPLE_AGE_SECONDS
            and 0 <= status_age <= IMU_MAX_STATUS_AGE_SECONDS
            and isinstance(gyro_rate, (int, float))
            and not isinstance(gyro_rate, bool)
            and math.isfinite(gyro_rate)
            and band_low <= gyro_rate <= band_high
            and isinstance(accel_rate, (int, float))
            and not isinstance(accel_rate, bool)
            and math.isfinite(accel_rate)
            and band_low <= accel_rate <= band_high
        )
        healthy = fresh
        return {"healthy": healthy, "status": state or "unavailable", "fresh": fresh}
    if kind == "tft":
        try:
            age = time.time() - Path(COMPONENTS[component]["status_file"]).stat().st_mtime
        except OSError:
            return {"healthy": False, "status": "no-status-file"}
        healthy = 0 <= age <= TFT_MAX_STATUS_AGE_SECONDS
        return {"healthy": healthy, "status": "ok" if healthy else "stale"}
    if kind == "camera":
        try:
            request = Request("http://127.0.0.1:8889/cam/", headers={"Connection": "close"})
            with urlopen(request, timeout=1.0) as response:
                healthy = 200 <= response.status < 400
        except Exception:
            healthy = False
        return {"healthy": healthy, "status": "ok" if healthy else "failed"}
    return {"healthy": None, "status": "unknown"}


def _component_status(component: str) -> dict[str, Any]:
    config = COMPONENTS[component]
    unit = _unit(config["unit"])
    process = _process(unit["MainPID"])
    current_target = None
    active_id = None
    current = Path(config["current"]) if config.get("current") else None
    if current is not None:
        try:
            resolved = current.resolve(strict=True)
            root_matches = resolved.parent == Path(config["artifact_root"]).resolve()
            if root_matches and re.fullmatch(r"[0-9a-f]{64}", resolved.name):
                current_target, active_id = resolved, resolved.name
            elif (
                component == "gimbal-control-runtime"
                and root_matches
                and process.get("release_id")
                and resolved.name == f"control-runtime-{process['release_id'][:12]}"
            ):
                current_target, active_id = resolved, process["release_id"]
        except OSError:
            pass
    elif component == "tft-status" and re.fullmatch(r"[0-9a-f]{64}", process.get("release_id") or ""):
        candidate = Path(config["artifact_root"]) / process["release_id"]
        if candidate.is_dir():
            current_target, active_id = candidate, process["release_id"]
    has_manifest = component not in {"camera-stream", "tft-status"}
    runtime_manifest, manifest_error = _read_manifest(component, current_target, process) if has_manifest else (None, None)
    record, record_error = _read_deployment_record(component, active_id or process.get("release_id"))
    metadata = record or runtime_manifest or {}
    release_id = metadata.get("release_id") if isinstance(metadata.get("release_id"), str) else active_id
    commit_field = "commit" if component == "tft-status" else "source_commit"
    source_commit = metadata.get(commit_field) if isinstance(metadata.get(commit_field), str) else None
    hashes = _artifact_hashes(metadata, component, current_target)
    if component == "camera-stream" and not hashes:
        for relative, path in config["artifact_paths"].items():
            try:
                hashes[relative] = hashlib.sha256(Path(path).read_bytes()).hexdigest()
            except OSError:
                pass
    if component == "camera-stream" and record is None and hashes:
        record, record_error = _camera_backup_record(hashes)
        if record is not None:
            metadata = record
            release_id = record.get("release_id") if isinstance(record.get("release_id"), str) else release_id
            source_commit = record.get("source_commit") if isinstance(record.get("source_commit"), str) else None
            hashes = _artifact_hashes(record, component, current_target)
    seal_ok = False
    reason = None if record is not None or runtime_manifest is not None else record_error or manifest_error
    if record is not None and "record_sha256" in record:
        seal_ok = _digest_record(record, "record_sha256")
    elif record is not None and "receipt_sha256" in record:
        seal_ok = _digest_record(record, "receipt_sha256")
    elif record is not None and "backup_sha256" in record:
        seal_ok = _digest_record(record, "backup_sha256")
    elif runtime_manifest is not None and "manifest_sha256" in runtime_manifest:
        seal_ok = _digest_record(runtime_manifest, "manifest_sha256")
    elif runtime_manifest is not None and source_commit is None:
        # Legacy root-owned runtime manifests had no digest; their release id and
        # loaded process identity are independently checked below.
        seal_ok = True
    source_proven = bool(
        isinstance(source_commit, str)
        and COMMIT_RE.fullmatch(source_commit)
        and release_id
        and seal_ok
        and hashes
        and (active_id is None or active_id == release_id)
    )
    if not source_proven and source_commit:
        reason = reason or "release record seal is invalid"
    if not source_commit and release_id:
        reason = reason or "source commit missing; try deterministic local Git history matching"
    process_identity: dict[str, Any] | None = None
    if component == "tailnet-panel":
        response = _http_json(config["health_url"])
        process_identity = response.get("release") if isinstance(response.get("release"), dict) else None
    elif component == "gimbal-control-runtime":
        response = _http_json(config["health_url"])
        gimbal = response.get("gimbal") if isinstance(response.get("gimbal"), dict) else {}
        process_identity = gimbal.get("runtime_release") if isinstance(gimbal.get("runtime_release"), dict) else None
    elif component == "imu-observer":
        try:
            status = json.loads(Path(config["status_file"]).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            status = {}
        process_identity = status.get("runtime_release") if isinstance(status.get("runtime_release"), dict) else None
    elif component == "fan-control":
        response = _http_json("http://100.99.30.38:8766/api/fan/release")
        process_identity = response.get("release") if isinstance(response.get("release"), dict) else None
    elif component == "tft-status":
        try:
            status = json.loads(Path(config["status_file"]).read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError, json.JSONDecodeError):
            status = {}
        process_identity = status.get("runtime_release") if isinstance(status, dict) and isinstance(status.get("runtime_release"), dict) else None
    process_release = process.get("release_id") or (process_identity or {}).get("release_id")
    raw_loaded = (process_identity or {}).get("artifacts", {})
    loaded = raw_loaded if isinstance(raw_loaded, dict) else {}
    normalized: dict[str, str] = {}
    for path, digest in loaded.items():
        for relative in config["artifacts"]:
            if path == relative or path.endswith("/" + relative):
                normalized[relative] = digest
    runtime_hashes_match = bool(hashes) and all(
        normalized.get(path) == digest
        for path, digest in hashes.items()
        if path != "deploy/units/pan-tilt-gimbal-panel.service"
    )
    if component == "tft-status":
        # The renderer reports its own file and package hashes, not one per artifact.
        renderer = config["renderer_path"]
        identity = process_identity or {}
        if isinstance(identity.get("artifact_sha256"), str):
            normalized = {renderer: identity["artifact_sha256"]}
        runtime_hashes_match = bool(
            hashes
            and identity.get("release_id") == release_id
            and identity.get("artifact_sha256") == hashes.get(renderer)
            and (record or {}).get("display_package_sha256") == identity.get("package_artifact_sha256")
        )
    files_match = bool(hashes)
    for relative, digest in hashes.items():
        if component == "camera-stream":
            file_path = Path(config["artifact_paths"].get(relative, ""))
        elif current_target is not None:
            file_path = current_target / relative
        else:
            files_match = False
            break
        try:
            files_match = files_match and hashlib.sha256(file_path.read_bytes()).hexdigest() == digest
        except OSError:
            files_match = False
    running = unit["ActiveState"] == "active" and process["pid"] is not None
    consistency = {
        "active_release_matches_process": not running or active_id == process_release,
        "process_identity_matches_release": not running or (release_id is not None and process_release == release_id),
        "record_matches_active_release": not running or (release_id is not None and active_id == release_id),
        "release_files_match_record": files_match,
        "loaded_artifacts_match_record": runtime_hashes_match if running and component != "camera-stream" else None,
    }
    consistent = all(value is True for value in consistency.values() if value is not None)
    result = {
        "component": component,
        "unit": config["unit"],
        "service": unit,
        "active_release_id": active_id,
        "process": process,
        "process_release_id": process_release,
        "release_id": release_id,
        "source_commit": source_commit if source_proven else None,
        "source_proof": "sealed-release-record" if source_proven else "unproven",
        "source_reason": None if source_proven else reason or "no complete release identity proof",
        "adapter_version": metadata.get("adapter_version"),
        "published_at_utc": metadata.get("published_at_utc", metadata.get("created_at_utc")),
        "artifact_hashes": hashes,
        "loaded_artifact_hashes": normalized,
        "consistency": consistency,
        "consistent": consistent,
        "health": _health(component, unit),
    }
    startup_diagnostic = _startup_diagnostic(component, unit)
    if startup_diagnostic is not None:
        result["startup_journal"] = startup_diagnostic["journal"]
        result["gpio17_physical_readback"] = startup_diagnostic["gpio17_physical_readback"]
    return result


def snapshot() -> dict[str, Any]:
    if socket.gethostname().split(".")[0].casefold() != "lyra":
        raise RuntimeError("status query did not execute on Lyra")
    return {
        "schema": "pan-tilt-gimbal.runtime-status.v1",
        "observed_at_utc": datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z"),
        "host": socket.gethostname(),
        "components": [_component_status(name) for name in COMPONENTS],
    }


if __name__ == "__main__":
    try:
        print(json.dumps(snapshot(), sort_keys=True, separators=(",", ":")))
    except Exception as error:
        print(json.dumps({"status": "error", "error": f"{type(error).__name__}: {error}"}, sort_keys=True))
        raise SystemExit(1)
