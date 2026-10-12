#!/usr/bin/env python3
"""Manifest-bound, rollback-capable release adapter for the legacy CAN owner.

This adapter updates the existing monolithic API in place. It does not install
the split control/API units. The handoff is allowed only while GPIO17 is
physically read back low, all control leases and experiments are idle, and the
current API process is the sole known owner of the CANable. Tailnet API ingress
and the panel are briefly gated while systemd stops the old owner, switches the
immutable release link, and starts the same service with a hash-sealed runtime
manifest.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import io
import json
import re
import shlex
import subprocess
import tarfile
import zlib
from typing import Any


TARGET = "chenliangyu@100.99.30.38"
ADAPTER_VERSION = "5"
ARTIFACT_PATHS = (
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
)
RECOVERY_OMITTED_ARTIFACT = "src/gimbalctl/phase1/tref_search.py"
RECOVERY_ARTIFACT_PATHS = tuple(path for path in ARTIFACT_PATHS if path != RECOVERY_OMITTED_ARTIFACT)
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")


_REMOTE_SOURCE_TEMPLATE = r'''
from __future__ import annotations
import base64, fcntl, hashlib, ipaddress, json, os, re, shutil, socket, stat, subprocess, sys, tarfile, tempfile, time
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath
from urllib.request import Request, urlopen

TARGET_HOST = "Lyra"
TAILNET_IP = "100.99.30.38"
ADAPTER_VERSION = "5"
API_URL = "http://100.99.30.38:8765/api/status"
# Acceptance band per IMU observer stream rate (the API reports it as `imu.stream_hz`): the historical
# 45-60 Hz at 52 Hz, +-15% around nominal * 1.0133 for the faster rates; a test keeps it equal to
# gimbalctl.hardware.imu_timing. A status that reports no valid rate is held to the 52 Hz band.
IMU_STREAM_BANDS = {52: (45.0, 60.0), **{hz: (nominal * 1.0133 * 0.85, nominal * 1.0133 * 1.15) for hz, nominal in ((104, 104.1667), (208, 208.3333), (416, 416.6667))}}
ROOT = Path("/home/chenliangyu/pan-tilt-gimbal")
RELEASES = ROOT / "releases"
CURRENT = ROOT / "current"
BACKUPS = RELEASES / "control-runtime-backups"
MANIFEST_ROOT = Path("/var/lib/pan-tilt-gimbal-control/releases")
ARCHIVE_ROOT = Path("/var/lib/pan-tilt-gimbal-imu-observer/experiments")
DROPIN = Path("/etc/systemd/system/pan-tilt-gimbal-api.service.d/90-control-runtime-release.conf")
LOCK = Path("/tmp/pan-tilt-gimbal-control-runtime-release.lock")
API_UNIT = "pan-tilt-gimbal-api.service"
PANEL_UNIT = "pan-tilt-gimbal-panel.service"
IMU_UNIT = "pan-tilt-gimbal-imu-observer.service"
CONTROL_UNIT = "pan-tilt-gimbal-control.service"
OLD_API_UNITS = ("p900-gimbal-api.service",)
OTHER_UNITS = ("pan-tilt-gimbal-fan-api.service", "pan-tilt-gimbal-imu-observer.service", "pan-tilt-gimbal-tft-display.service", "p900-gpio-safe-off.service")
ALL_UNITS = (API_UNIT, PANEL_UNIT, CONTROL_UNIT, *OLD_API_UNITS, *OTHER_UNITS)
CAN_LINK = Path("/dev/serial/by-id/usb-Openlight_Labs_CANable2_b158aa7_github.com_normaldotcom_canable2.git_2064337C3630-if00")
CAN_DEVICE = str(CAN_LINK.resolve())
ARTIFACTS = __CONTROL_RUNTIME_ARTIFACTS__
# Retired runner sources are dropped from the copied release; they are not part
# of the transferred closure and no longer imported by the API.
RETIRED_ARTIFACTS = __CONTROL_RUNTIME_RETIRED_ARTIFACTS__
RECOVERY_OMITTED_ARTIFACT = "src/gimbalctl/phase1/tref_search.py"
RECOVERY_ARTIFACTS = tuple(path for path in ARTIFACTS if path != RECOVERY_OMITTED_ARTIFACT)
DROPIN_MARKER = b"# Managed by the manifest-bound gimbal control-runtime release adapter.\n"
# The API's F5 pacer child requests SCHED_FIFO at this priority; the drop-in grants exactly it.
F5_PACER_RTPRIO = 30
F5_PACER_MODULE = "gimbalctl.can.f5_pacer"
# Releases published before the package restructuring spawn the pacer under its flat module name;
# upgrade and rollback verification must still recognise that child.
LEGACY_F5_PACER_MODULE = "gimbalctl.f5_pacer"
FIREWALL_ARGS = ["-i", "tailscale0", "-p", "tcp", "-d", TAILNET_IP, "--dport", "8765", "-j", "DROP"]
PREFLIGHT_CHECKS = (
    "host_is_lyra", "legacy_monolith_is_active", "control_api_healthy",
    "motor_power_gpio17_is_low", "gpio17_pin_readback_low", "speed_leases_idle", "experiment_runtime_idle", "motion_duration_study_idle", "motion_speed_ladder_idle",
    "planned_motion_is_idle", "no_imu_capture_active", "fixed_can_device_is_present", "can_device_has_no_foreign_owner",
    "split_control_core_is_inactive", "release_root_is_managed", "release_destination_is_unused",
    "phase1_archive_root_is_real_and_user_writable",
    "runtime_dropin_is_absent_or_managed", "tailnet_api_listener_is_expected",
    "tailnet_gate_is_available", "panel_state_is_readable", "systemd_state_is_readable",
    "privileged_execution_available",
)
RUNTIME_CHECKS = (
    "api_service_active", "current_release_matches", "process_release_matches",
    "loaded_artifact_hashes_match", "api_status_ready", "tilt_ratio_is_four_to_one",
    "planned_position_mode_is_100hz", "motor_power_gpio17_unchanged", "gpio17_pin_readback_low",
    "panel_service_restored", "imu_observer_unchanged", "imu_observer_ready", "other_services_unchanged",
    "phase1_archive_write_access_is_active", "realtime_priority_limit_is_active",
    "api_kill_mode_is_control_group", "can_device_has_no_foreign_owner",
    "systemd_state_is_readable", "tailnet_api_listener_is_expected",
)

def run(args, *, input_bytes=None, timeout=20, required=True):
    try:
        result = subprocess.run(args, input=input_bytes, capture_output=True, timeout=timeout, check=False)
    except (OSError, subprocess.TimeoutExpired) as exc:
        if required:
            raise RuntimeError(f"command failed: {args[0]}: {exc}") from exc
        return None
    if result.returncode and required:
        raise RuntimeError(f"{args[0]} failed: {result.stderr.decode('utf-8', 'replace').strip()}")
    return result

def sudo(*args, input_bytes=None, timeout=20, required=True):
    return run(["sudo", "-n", *args], input_bytes=input_bytes, timeout=timeout, required=required)

def systemd(unit):
    props = ("LoadState", "ActiveState", "SubState", "MainPID", "UnitFileState", "ExecStart", "DropInPaths", "Environment", "User", "Group", "ReadWritePaths", "LimitRTPRIO", "LimitRTPRIOSoft", "RestrictRealtime", "KillMode")
    result = run(["systemctl", "show", unit, *(part for name in props for part in ("-p", name))], required=False)
    if result is None or result.returncode:
        return {"LoadState": "query-error", "ActiveState": "unknown", "SubState": "unknown", "MainPID": "0", "UnitFileState": "unknown", "ExecStart": "", "DropInPaths": "", "Environment": "", "User": "", "Group": "", "ReadWritePaths": "", "LimitRTPRIO": "", "LimitRTPRIOSoft": "", "RestrictRealtime": "", "KillMode": ""}
    values = {}
    for line in result.stdout.decode("utf-8", "replace").splitlines():
        key, sep, value = line.partition("=")
        if sep: values[key] = value
    return values

def control_runtime_dropin(release_id, manifest_path):
    return (
        DROPIN_MARKER
        + b"[Service]\n"
        + b"ReadWritePaths=" + str(ARCHIVE_ROOT).encode() + b"\n"
        + b"LimitRTPRIO=" + str(F5_PACER_RTPRIO).encode() + b"\n"
        + b"RestrictRealtime=no\n"
        + b"KillMode=control-group\n"
        + b"Environment=GIMBAL_RELEASE_ID=" + release_id.encode() + b"\n"
        + b"Environment=GIMBAL_RELEASE_ARTIFACTS_FILE=" + str(manifest_path).encode() + b"\n"
    )

def phase1_archive_write_access_ready(unit, dropin_bytes):
    return (
        unit.get("User") == "chenliangyu"
        and ARCHIVE_ROOT.is_dir()
        and not ARCHIVE_ROOT.is_symlink()
        and os.access(ARCHIVE_ROOT, os.W_OK, effective_ids=True)
        and str(ARCHIVE_ROOT) in unit.get("ReadWritePaths", "").split()
        and dropin_bytes is not None
        and dropin_bytes.startswith(DROPIN_MARKER)
        and (b"ReadWritePaths=" + str(ARCHIVE_ROOT).encode() + b"\n") in dropin_bytes
    )

def realtime_priority_limit_ready(unit, dropin_bytes, limits_text):
    expected = str(F5_PACER_RTPRIO)
    limit = re.search(r"(?m)^Max realtime priority[ \t]+(\S+)[ \t]+(\S+)", limits_text or "")
    return (
        unit.get("LimitRTPRIO") == expected
        and unit.get("LimitRTPRIOSoft") == expected
        and unit.get("RestrictRealtime") == "no"
        and limit is not None and limit.groups() == (expected, expected)
        and dropin_bytes is not None and dropin_bytes.startswith(DROPIN_MARKER)
        and (b"\nLimitRTPRIO=" + expected.encode() + b"\n") in dropin_bytes
        and b"\nRestrictRealtime=no\n" in dropin_bytes
    )

def control_group_kill_mode_ready(unit, dropin_bytes):
    return (
        unit.get("KillMode") == "control-group"
        and dropin_bytes is not None and dropin_bytes.startswith(DROPIN_MARKER)
        and b"\nKillMode=control-group\n" in dropin_bytes
    )

def proc_text(pid, name):
    if not (isinstance(pid, str) and pid.isdigit() and int(pid) > 0): return None
    try: return Path(f"/proc/{pid}/{name}").read_bytes().decode("utf-8", "replace")
    except OSError: return None

def f5_pacer_child_verified(pid, main_pid):
    # A vanished or unreadable /proc entry is never an allowed pacer.
    status, cgroup, cmdline = (proc_text(pid, name) for name in ("status", "cgroup", "cmdline"))
    if status is None or cgroup is None or cmdline is None: return False
    parent = re.search(r"(?m)^PPid:[ \t]*([0-9]+)[ \t]*$", status)
    argv = cmdline.split("\0")
    return (
        parent is not None and parent.group(1) == main_pid
        and any(line.count(":") >= 2 and PurePosixPath(line.split(":", 2)[2]).name == API_UNIT for line in cgroup.splitlines())
        and any(argv[index] == "-m" and argv[index + 1] in (F5_PACER_MODULE, LEGACY_F5_PACER_MODULE) for index in range(len(argv) - 1))
    )

def running_api_can_holders(holders, main_pid):
    """A running API holds the CANable itself and through at most one verified F5 pacer child."""
    main_known = isinstance(main_pid, str) and main_pid.isdigit() and int(main_pid) > 0
    roles = {
        holder: "api_main_pid" if main_known and holder == main_pid
        else "f5_pacer_child" if main_known and f5_pacer_child_verified(holder, main_pid)
        else "foreign"
        for holder in sorted(holders)
    }
    allowed = "foreign" not in roles.values() and list(roles.values()).count("f5_pacer_child") <= 1
    return allowed, roles

def normalized_exec_start(value):
    if not isinstance(value, str): return value
    return re.sub(r"; start_time=.*?; stop_time=.*?; pid=.*?; code=.*?; status=.*? }$", " }", value)

def service_snapshot():
    return {unit: {"load": state.get("LoadState"), "active": state.get("ActiveState"), "sub": state.get("SubState"), "pid": state.get("MainPID"), "enabled": state.get("UnitFileState"), "exec": normalized_exec_start(state.get("ExecStart"))} for unit in ALL_UNITS for state in [systemd(unit)]}

def api_status():
    try:
        request = Request(API_URL, headers={"Cache-Control": "no-cache"})
        with urlopen(request, timeout=2.0) as response:
            body = json.load(response)
            return body if response.status == 200 and isinstance(body, dict) else {}
    except Exception:
        return {}

def api_gimbal(payload=None):
    payload = api_status() if payload is None else payload
    return payload.get("gimbal") if isinstance(payload.get("gimbal"), dict) else {}

def imu_observer_ready(payload):
    imu = api_gimbal(payload).get("imu")
    if not isinstance(imu, dict) or imu.get("state") != "sampling_52hz" or imu.get("fresh") is not True:
        return False
    latest = imu.get("latest") if isinstance(imu.get("latest"), dict) else {}
    metrics = latest.get("metrics") if isinstance(latest.get("metrics"), dict) else {}
    stream_hz = imu.get("stream_hz")
    low, high = IMU_STREAM_BANDS.get(stream_hz if type(stream_hz) is int else 52, IMU_STREAM_BANDS[52])
    return all(
        isinstance(metrics.get(key), (int, float))
        and not isinstance(metrics.get(key), bool)
        and low <= metrics[key] <= high
        for key in ("gyro_sample_rate_hz", "accel_sample_rate_hz")
    )

def wait_imu_observer(timeout=15):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if imu_observer_ready(api_status()): return True
        time.sleep(0.2)
    return False

def same_service_state(actual, expected, *, process_may_restart=False):
    if not isinstance(actual, dict) or not isinstance(expected, dict): return False
    actual = dict(actual)
    expected = dict(expected)
    if process_may_restart:
        actual.pop("pid", None)
        expected.pop("pid", None)
    return actual == expected

def gpio17_is_low(payload=None):
    g = api_gimbal(payload) if payload else {}
    power = g.get("motor_power") if isinstance(g.get("motor_power"), dict) else {}
    api_low = power.get("physical_level") == 0 and power.get("enabled") is False
    result = run(["pinctrl", "get", "17"], required=False)
    if result is None or result.returncode: return False
    text = result.stdout.decode("utf-8", "replace").casefold()
    pin_low = bool(re.search(r"(?:=\s*0\s*$|\blo\b)", text))
    return api_low and pin_low

def managed_directory(path, expected_uid):
    try: info = path.lstat()
    except OSError: return False
    return stat.S_ISDIR(info.st_mode) and info.st_uid == expected_uid and not (info.st_mode & 0o022)

def idle_capture():
    request_path = Path("/run/pan-tilt-gimbal-imu-observer/experiment-capture-request.json")
    status_path = Path("/run/pan-tilt-gimbal-imu-observer/experiment-capture-status.json")
    try:
        request_stat = request_path.lstat()
    except FileNotFoundError:
        request_stat = None
    except OSError:
        return False
    try:
        status_stat = status_path.lstat()
    except FileNotFoundError:
        status_stat = None
    except OSError:
        return False
    if request_stat is None and status_stat is None: return True
    if request_stat is not None and (not stat.S_ISREG(request_stat.st_mode) or request_path.is_symlink()): return False
    if status_stat is not None and (not stat.S_ISREG(status_stat.st_mode) or status_path.is_symlink()): return False
    try:
        request = json.loads(request_path.read_text()) if request_stat else None
        status = json.loads(status_path.read_text()) if status_stat else None
    except (OSError, ValueError, UnicodeDecodeError):
        return False
    if not isinstance(request, dict):
        return isinstance(status, dict) and status.get("state") in {"complete", "cancelled", "failed", "error"}
    if not isinstance(status, dict) or status.get("request_id") != request.get("request_id"): return False
    return status.get("state") in {"complete", "cancelled", "failed", "error"}

def can_holders():
    try:
        if not stat.S_ISCHR(Path(CAN_DEVICE).stat().st_mode): return set(), False
    except OSError:
        return set(), False
    fuser = shutil.which("fuser")
    if not fuser: return set(), False
    result = sudo(fuser, "-n", "file", CAN_DEVICE, required=False)
    if result is None or result.returncode not in {0, 1}: return set(), False
    error_text = result.stderr.decode("utf-8", "replace").casefold()
    if any(marker in error_text for marker in ("cannot stat", "permission denied", "not found", "no such file")):
        return set(), False
    # fuser versions differ on whether holder PIDs go to stdout or stderr.
    # Inspect both streams so a PID on stderr cannot look like a free device.
    output = result.stdout.decode("utf-8", "replace") + " " + result.stderr.decode("utf-8", "replace")
    holders = set(re.findall(r"(?<!\S)[0-9]+(?!\S)", output))
    return holders, True

def physical_gpio17_readback():
    result = run(["pinctrl", "get", "17"], timeout=2, required=False)
    if result is None:
        return {"level": "unknown", "status": "unavailable", "raw_output": ""}
    raw = result.stdout[:512]
    text = raw.decode("utf-8", "replace")
    low = bool(re.search(r"(?<![A-Za-z0-9_])(?:lo|dl)(?![A-Za-z0-9_])", text, re.I))
    high = bool(re.search(r"(?<![A-Za-z0-9_])(?:hi|dh)(?![A-Za-z0-9_])", text, re.I))
    complete = result.returncode == 0 and len(result.stdout) <= 512
    level = "low" if complete and low and not high else "high" if complete and high and not low else "unknown"
    return {"level": level, "status": "ok" if complete else "failed_or_truncated", "raw_output": text}

def recovery_backup(rid, commit):
    try:
        info = BACKUPS.lstat()
        if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or stat.S_IMODE(info.st_mode) & 0o077:
            return None, "backup_root_unmanaged"
        matches = list(BACKUPS.glob(f"*-{rid[:12]}.json"))
        if len(matches) != 1:
            return None, "backup_missing_or_ambiguous"
        path = matches[0]
        item = path.lstat()
        if (not stat.S_ISREG(item.st_mode) or item.st_nlink != 1 or item.st_uid != os.getuid()
                or stat.S_IMODE(item.st_mode) != 0o600 or path.is_symlink()
                or not path.resolve().is_relative_to(BACKUPS.resolve())):
            return None, "backup_file_unmanaged"
        record = json.loads(path.read_text(encoding="utf-8"))
        if (not isinstance(record, dict) or not verify_seal(record, "backup_sha256")
                or record.get("schema") != "pan-tilt-gimbal-control-runtime-backup.v1"
                or record.get("release_id") != rid or record.get("source_commit") != commit):
            return None, "backup_seal_or_identity_invalid"
        services = record.get("services_before")
        if not isinstance(services, dict):
            return None, "backup_service_snapshot_missing"
        for unit in (API_UNIT, PANEL_UNIT, IMU_UNIT):
            state = services.get(unit)
            if not isinstance(state, dict) or state.get("active") not in {"active", "inactive"}:
                return None, "backup_service_state_unknown"
        if services[API_UNIT].get("active") != "active":
            return None, "prior_api_was_not_active"
        if record.get("panel_was_active") is not (services[PANEL_UNIT].get("active") == "active"):
            return None, "backup_panel_state_mismatch"
        previous = Path(record.get("previous_release", ""))
        previous_info = previous.lstat()
        if (not stat.S_ISDIR(previous_info.st_mode) or previous.is_symlink()
                or previous.resolve().parent != RELEASES.resolve()
                or not re.fullmatch(r"control-runtime-[0-9a-f]{12}", previous.name)):
            return None, "backup_previous_release_unmanaged"
        if record.get("prior_dropin_exists") is not True or not isinstance(record.get("prior_dropin_b64"), str):
            return None, "prior_managed_dropin_missing"
        old_dropin = base64.b64decode(record["prior_dropin_b64"], validate=True)
        if (hashlib.sha256(old_dropin).hexdigest() != record.get("prior_dropin_sha256")
                or not old_dropin.startswith(DROPIN_MARKER)):
            return None, "prior_dropin_backup_invalid"
        match = re.search(rb"(?m)^Environment=GIMBAL_RELEASE_ID=([0-9a-f]{64})$", old_dropin)
        manifest_match = re.search(rb"(?m)^Environment=GIMBAL_RELEASE_ARTIFACTS_FILE=(.+)$", old_dropin)
        if not match or not manifest_match:
            return None, "prior_dropin_identity_missing"
        prior_rid = match.group(1).decode("ascii")
        prior_manifest = Path(manifest_match.group(1).decode("utf-8"))
        if prior_manifest != MANIFEST_ROOT / f"{prior_rid}.json":
            return None, "prior_manifest_path_unmanaged"
        pinfo = prior_manifest.lstat()
        prior_value = json.loads(prior_manifest.read_text(encoding="utf-8"))
        if (not stat.S_ISREG(pinfo.st_mode) or pinfo.st_uid != 0 or pinfo.st_nlink != 1
                or stat.S_IMODE(pinfo.st_mode) & 0o022 or prior_manifest.is_symlink()
                or not verify_seal(prior_value, "manifest_sha256")
                or prior_value.get("release_id") != prior_rid
                or prior_value.get("component") != "gimbal-control-runtime"):
            return None, "prior_runtime_manifest_invalid"
        prior_artifacts = prior_value.get("artifacts")
        if not isinstance(prior_artifacts, dict) or not prior_artifacts:
            return None, "prior_runtime_artifacts_missing"
        prior_hashes = {}
        for absolute, digest in prior_artifacts.items():
            artifact_path = Path(absolute)
            if (not artifact_path.is_relative_to(previous) or artifact_path.is_symlink()
                    or not re.fullmatch(r"[0-9a-f]{64}", digest)):
                return None, "prior_runtime_artifact_path_invalid"
            relative = artifact_path.relative_to(previous).as_posix()
            if relative not in ARTIFACTS:
                return None, "prior_runtime_artifact_not_allowlisted"
            finfo = artifact_path.lstat()
            if not stat.S_ISREG(finfo.st_mode) or hashlib.sha256(artifact_path.read_bytes()).hexdigest() != digest:
                return None, "prior_runtime_artifact_hash_mismatch"
            prior_hashes[relative] = digest
        prior_identity = hashlib.sha256()
        prior_identity.update(f"source_commit={prior_value.get('source_commit')}\n".encode())
        for relative in (path for path in ARTIFACTS if path in prior_hashes):
            prior_identity.update(f"{relative}={prior_hashes[relative]}\n".encode())
        if prior_identity.hexdigest() != prior_rid:
            return None, "prior_runtime_release_id_mismatch"
        return {"path": str(path), "record": record, "previous_release": previous,
                "prior_dropin": old_dropin, "prior_release_id": prior_rid,
                "prior_commit": prior_value.get("source_commit"), "prior_hashes": prior_hashes}, None
    except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError, base64.binascii.Error):
        return None, "backup_or_previous_release_unreadable"

def failed_apply_recovery_preconditions(rid, api, gpio, holders, holders_known, current_matches,
                                        backup_ok, dropin_ok, runtime_manifest_ok, artifacts_ok,
                                        prior_apply_services_known):
    api_state = api.get("ActiveState")
    api_pid = api.get("MainPID")
    api_check = (api.get("LoadState") == "loaded" and api_state == "failed" and api_pid == "0") if (
        api.get("LoadState") not in {None, "unknown", "query-error"}
        and api_state not in {None, "unknown", "query-error"}
        and api_pid not in {None, "unknown", "query-error"}
    ) else None
    gpio_check = None if gpio.get("level") == "unknown" else gpio.get("level") == "low"
    can_check = None if not holders_known else not holders
    checks = {
        "api_failed_with_no_pid": api_check,
        "gpio17_physical_low": gpio_check,
        "can_ownership_known_and_empty": can_check,
        "current_release_matches_failed_manifest": current_matches,
        "sealed_backup_matches_failed_manifest": backup_ok,
        "failed_release_dropin_is_managed": dropin_ok,
        "failed_runtime_manifest_matches": runtime_manifest_ok,
        "failed_release_artifacts_match": artifacts_ok,
        "API_panel_IMU_states_are_readable": prior_apply_services_known,
    }
    return checks

def root_managed_runtime_manifest(path, value, rid, commit, expected_artifacts):
    try:
        info = path.lstat()
        return (
            stat.S_ISREG(info.st_mode) and info.st_uid == 0 and info.st_nlink == 1
            and not (stat.S_IMODE(info.st_mode) & 0o022) and not path.is_symlink()
            and verify_seal(value, "manifest_sha256")
            and value.get("component") == "gimbal-control-runtime"
            and value.get("release_id") == rid and value.get("source_commit") == commit
            and value.get("artifacts") == expected_artifacts
        )
    except (OSError, ValueError, TypeError):
        return False

def root_managed_dropin_matches(expected):
    try:
        info = DROPIN.lstat()
        return (
            stat.S_ISREG(info.st_mode) and info.st_uid == 0 and info.st_nlink == 1
            and not (stat.S_IMODE(info.st_mode) & 0o022) and not DROPIN.is_symlink()
            and DROPIN.read_bytes() == expected
        )
    except OSError:
        return False

def managed_release_directory(path):
    try:
        info = path.lstat()
        return (
            stat.S_ISDIR(info.st_mode) and not path.is_symlink()
            and path.resolve().parent == RELEASES.resolve()
            and re.fullmatch(r"control-runtime-[0-9a-f]{12}", path.name) is not None
        )
    except OSError:
        return False

def runtime_artifacts_match(release_dir, hashes):
    if not managed_release_directory(release_dir):
        return False
    for relative, digest in hashes.items():
        relative_path = Path(relative)
        if relative_path.is_absolute() or ".." in relative_path.parts or not re.fullmatch(r"[0-9a-f]{64}", digest):
            return False
        target = release_dir
        try:
            for index, part in enumerate(relative_path.parts):
                target = target / part
                info = target.lstat()
                if target.is_symlink():
                    return False
                if index < len(relative_path.parts) - 1 and not stat.S_ISDIR(info.st_mode):
                    return False
                if index == len(relative_path.parts) - 1:
                    if not stat.S_ISREG(info.st_mode) or hashlib.sha256(target.read_bytes()).hexdigest() != digest:
                        return False
        except OSError:
            return False
    return True

def inactive_control_owners():
    units = (CONTROL_UNIT, *OLD_API_UNITS)
    states = {unit: systemd(unit) for unit in units}
    known_inactive = all(
        state.get("LoadState") in {"loaded", "not-found"}
        and state.get("ActiveState") == "inactive"
        and state.get("MainPID") == "0"
        for state in states.values()
    )
    return states, known_inactive

def ensure_tailnet_gate():
    try:
        if firewall_present():
            return True
    except Exception:
        pass
    # A duplicate DROP rule is restrictive; insert when gate state is ambiguous.
    sudo("iptables", "-w", "-I", "INPUT", "1", *FIREWALL_ARGS, required=False)
    try:
        return firewall_present()
    except Exception:
        return None

def recover_failed_apply(rid, commit, hashes):
    checks = {}
    evidence = {"release_id": rid, "source_commit": commit}
    gate_touched = False
    try:
        api = systemd(API_UNIT)
        non_monolithic_owners, non_monolithic_owners_inactive = inactive_control_owners()
        initial_services = service_snapshot()
        panel_state = initial_services.get(PANEL_UNIT, {})
        imu_state = initial_services.get(IMU_UNIT, {})
        prior_apply_services_known = (
            panel_state.get("load") == "loaded" and panel_state.get("active") in {"active", "inactive"}
            and imu_state.get("load") == "loaded" and imu_state.get("active") in {"active", "inactive"}
            and initial_services.get(API_UNIT, {}).get("active") == api.get("ActiveState")
            and initial_services.get(API_UNIT, {}).get("pid") == api.get("MainPID")
            and non_monolithic_owners_inactive
        )
        gpio = physical_gpio17_readback()
        holders, holders_known = can_holders()
        expected_new = RELEASES / f"control-runtime-{rid[:12]}"
        current_matches = (
            managed_release_directory(expected_new) and CURRENT.is_symlink()
            and CURRENT.resolve(strict=True) == expected_new.resolve(strict=True)
        )
        backups, backup_error = recovery_backup(rid, commit)
        backup_ok = backups is not None
        failed_dropin = control_runtime_dropin(rid, MANIFEST_ROOT / f"{rid}.json")
        dropin_ok = root_managed_dropin_matches(failed_dropin)
        runtime_manifest_path = MANIFEST_ROOT / f"{rid}.json"
        runtime_manifest_value = json.loads(runtime_manifest_path.read_text(encoding="utf-8"))
        expected_runtime_artifacts = {str(expected_new / path): digest for path, digest in hashes.items()}
        runtime_manifest_ok = root_managed_runtime_manifest(
            runtime_manifest_path, runtime_manifest_value, rid, commit, expected_runtime_artifacts
        )
        artifacts_ok = runtime_artifacts_match(expected_new, hashes)
        checks = failed_apply_recovery_preconditions(
            rid, api, gpio, holders, holders_known, current_matches, backup_ok,
            dropin_ok, runtime_manifest_ok, artifacts_ok, prior_apply_services_known,
        )
        evidence.update({"api_unit": api, "gpio17_physical_readback": gpio,
                         "services_before_recovery": initial_services,
                         "non_monolithic_owners_before_recovery": non_monolithic_owners,
                         "can_holders": sorted(holders), "can_holders_known": holders_known,
                         "backup_path": backups["path"] if backups else None,
                         "backup_validation_error": backup_error,
                         "ingress_gate_present_before": firewall_present()})
        if not all(checks.values()):
            return {"schema":"pan-tilt-gimbal.failed-apply-recovery-result.v1", "status":"refused",
                    "checks":checks, "evidence":evidence, "ingress_gate_left_in_place":firewall_present()}
        record = backups["record"]
        previous = backups["previous_release"]
        services_before = record["services_before"]
        gated_before = firewall_present()
        if not gated_before:
            gate_touched = True
            gate_tailnet(True)
        evidence["ingress_gate_created_by_recovery"] = not gated_before
        evidence["ingress_gate_present_after_admission"] = firewall_present()
        gate_confirmed_after_install = firewall_present()
        if not gate_confirmed_after_install:
            raise RuntimeError("Tailnet ingress gate could not be confirmed")
        gate_touched = True
        # Confirm no service changed as the gate was installed, then fence all restartable owners.
        api = systemd(API_UNIT)
        owners_after_gate, owners_after_gate_inactive = inactive_control_owners()
        gated_services = service_snapshot()
        if (not same_service_state(gated_services.get(API_UNIT), initial_services.get(API_UNIT))
                or not same_service_state(gated_services.get(PANEL_UNIT), initial_services.get(PANEL_UNIT))
                or not same_service_state(gated_services.get(IMU_UNIT), initial_services.get(IMU_UNIT))
                or not owners_after_gate_inactive):
            raise RuntimeError("API, panel, or IMU service state changed during ingress-gate admission")
        for unit in (API_UNIT, PANEL_UNIT, IMU_UNIT):
            sudo("systemctl", "stop", unit, timeout=30)
            if systemd(unit).get("ActiveState") == "failed":
                sudo("systemctl", "reset-failed", unit, timeout=10)
            if not wait_unit(unit, False, 20):
                raise RuntimeError(unit + " could not be fenced inactive under the ingress gate")
        # Re-read all mutable ownership and release facts after fencing and before switching the release.
        api = systemd(API_UNIT)
        gpio = physical_gpio17_readback()
        holders, holders_known = can_holders()
        fenced_services = service_snapshot()
        owners_after_fence, owners_after_fence_inactive = inactive_control_owners()
        gate_still_present = firewall_present()
        dropin_after_gate_ok = root_managed_dropin_matches(failed_dropin)
        runtime_after_gate = json.loads(runtime_manifest_path.read_text(encoding="utf-8"))
        runtime_after_gate_ok = root_managed_runtime_manifest(
            runtime_manifest_path, runtime_after_gate, rid, commit, expected_runtime_artifacts
        )
        artifacts_after_gate_ok = runtime_artifacts_match(expected_new, hashes)
        fence_checks = {
            "ingress_gate_still_present": gate_still_present,
            "API_inactive_without_PID": api.get("ActiveState") == "inactive" and api.get("MainPID") == "0",
            "split_and_legacy_owners_inactive": owners_after_fence_inactive,
            "GPIO17_still_low": gpio.get("level") == "low",
            "CAN_ownership_known_and_empty": holders_known and not holders,
            "failed_release_link_unchanged": CURRENT.is_symlink()
            and CURRENT.resolve(strict=True) == expected_new.resolve(strict=True),
            "API_panel_IMU_fenced_inactive": all(
                fenced_services.get(unit, {}).get("active") == "inactive"
                and fenced_services.get(unit, {}).get("pid") == "0"
                for unit in (API_UNIT, PANEL_UNIT, IMU_UNIT)
            ),
            "failed_release_dropin_unchanged": dropin_after_gate_ok,
            "failed_runtime_manifest_unchanged": runtime_after_gate_ok,
            "failed_release_artifacts_unchanged": artifacts_after_gate_ok,
        }
        evidence["post_fence_checks"] = fence_checks
        if not all(fence_checks.values()):
            raise RuntimeError("service fencing, ingress gate, GPIO17, CAN ownership, or release evidence changed before switching")
        evidence["non_monolithic_owners_after_fence"] = owners_after_fence
        atomic_link(previous)
        if current_link := (CURRENT.is_symlink() and CURRENT.resolve(strict=True) == previous.resolve(strict=True)):
            evidence["previous_release_link_restored"] = current_link
        else:
            raise RuntimeError("previous release link did not restore exactly")
        install_managed_dropin(backups["prior_dropin"], rid[:12] + "-failed-apply-recovery")
        if not DROPIN.is_file() or DROPIN.is_symlink() or DROPIN.read_bytes() != backups["prior_dropin"]:
            raise RuntimeError("previous managed systemd drop-in did not restore exactly")
        sudo("rm", "-f", str(runtime_manifest_path))
        sudo("systemctl", "daemon-reload")
        if services_before[API_UNIT]["active"] == "active":
            sudo("systemctl", "start", API_UNIT, timeout=30)
            if not wait_unit(API_UNIT, True, 20) or not wait_api():
                raise RuntimeError("previous monolithic API did not become healthy")
        else:
            raise RuntimeError("prior API active state is unsupported for failed-apply recovery")
        for unit in (IMU_UNIT, PANEL_UNIT):
            should_be_active = services_before[unit]["active"] == "active"
            now = systemd(unit).get("ActiveState")
            if should_be_active and now != "active":
                sudo("systemctl", "start", unit, timeout=30)
            elif not should_be_active and now == "active":
                sudo("systemctl", "stop", unit, timeout=30)
            if not wait_unit(unit, should_be_active, 20):
                raise RuntimeError(unit + " did not return to its prior active state")
            if unit == IMU_UNIT and should_be_active and not wait_imu_observer():
                raise RuntimeError("previously active IMU observer did not become healthy")
        restored = check_release_runtime(
            backups["prior_release_id"], backups["prior_commit"], backups["prior_hashes"],
            baseline=services_before,
        )
        evidence["restored_runtime_checks"] = restored["checks"]
        if not restored["passed"]:
            raise RuntimeError("previous runtime or prior service states failed verification")
        gate_tailnet(False)
        evidence["ingress_gate_removed_after_verification"] = not firewall_present()
        if firewall_present():
            gate_tailnet(True)
            raise RuntimeError("Tailnet ingress gate removal could not be confirmed")
        return {"schema":"pan-tilt-gimbal.failed-apply-recovery-result.v1", "status":"recovered",
                "checks":checks, "evidence":evidence, "restored_runtime_checks":restored["checks"],
                "ingress_gate_left_in_place":False}
    except Exception as error:
        evidence["error"] = str(error)
        if gate_touched:
            try:
                evidence["ingress_gate_left_in_place"] = ensure_tailnet_gate()
            except Exception as gate_error:
                evidence["ingress_gate_left_in_place"] = None
                evidence["ingress_gate_readback_error"] = str(gate_error)
        else:
            try:
                evidence["ingress_gate_left_in_place"] = firewall_present()
            except Exception as gate_error:
                evidence["ingress_gate_left_in_place"] = None
                evidence["ingress_gate_readback_error"] = str(gate_error)
        evidence["api_state_after_attempt"] = systemd(API_UNIT)
        evidence["gpio17_after_attempt"] = physical_gpio17_readback()
        holders_after_attempt, holders_known_after_attempt = can_holders()
        evidence["can_holders_after_attempt"] = sorted(holders_after_attempt)
        evidence["can_holders_known_after_attempt"] = holders_known_after_attempt
        status = "unknown" if evidence["ingress_gate_left_in_place"] is not True else "failed"
        return {"schema":"pan-tilt-gimbal.failed-apply-recovery-result.v1", "status":status,
                "checks":checks, "evidence":evidence, "ingress_gate_left_in_place":evidence["ingress_gate_left_in_place"]}

def adapter_exit_code(result):
    return 0 if result.get("passed") is True or result.get("status") in {"success", "rolled_back", "recovered"} else 1

def api_safety_checks(payload):
    g = api_gimbal(payload)
    power = g.get("motor_power") if isinstance(g.get("motor_power"), dict) else {}
    safety = g.get("safety") if isinstance(g.get("safety"), dict) else {}
    leases = safety.get("axes") if isinstance(safety.get("axes"), dict) else {}
    experiment = g.get("experiment") if isinstance(g.get("experiment"), dict) else {}
    duration_study = g.get("motion_duration_study") if isinstance(g.get("motion_duration_study"), dict) else {}
    motion = g.get("motion_control") if isinstance(g.get("motion_control"), dict) else None
    motion_idle = True
    if motion is not None:
        axes = motion.get("axes") if isinstance(motion.get("axes"), dict) else {}
        motion_idle = set(axes) == {"1", "2"} and all(
            isinstance(axis, dict)
            and axis.get("state") == "speed"
            and axis.get("reference_captured") is not True
            for axis in axes.values()
        )
    age = g.get("status_age_seconds")
    fresh = isinstance(age, (int, float)) and not isinstance(age, bool) and 0 <= age < 3.0
    return {
        "control_api_healthy": payload.get("status") == "ok" and fresh,
        "motor_power_gpio17_is_low": power.get("enabled") is False and power.get("physical_level") == 0,
        "speed_leases_idle": set(leases) == {"1", "2"} and all(isinstance(v, dict) and v.get("active") is False for v in leases.values()),
        "experiment_runtime_idle": experiment.get("state") in {"idle", "complete", "completed", "cancelled", "failed"},
        "motion_duration_study_idle": (
            "motion_duration_study" not in g
            or duration_study.get("state") in {"idle", "complete", "completed", "cancelled", "failed"}
        ),
        "planned_motion_is_idle": motion_idle,
    }

def legacy_speed_ladder_terminal_check(payload):
    """Gate upgrades from legacy APIs until any reported ladder session ends."""
    g = api_gimbal(payload)
    if "motion_speed_ladder" not in g:
        return True
    ladder = g.get("motion_speed_ladder")
    return isinstance(ladder, dict) and ladder.get("state") in {
        "idle", "completed", "cancelled", "failed",
    }

def preflight(rid, commit, hashes):
    host = socket.gethostname().casefold() == "lyra"
    api = systemd(API_UNIT)
    panel = systemd(PANEL_UNIT)
    control = systemd(CONTROL_UNIT)
    legacy_old = [systemd(unit) for unit in OLD_API_UNITS]
    all_units = service_snapshot()
    pid = api.get("MainPID", "0")
    api_exec = api.get("ExecStart", "")
    status = api_status()
    g = api_gimbal(status)
    try:
        fixed_can_device = CAN_LINK.is_symlink() and CAN_LINK.resolve(strict=True) == Path(CAN_DEVICE) and stat.S_ISCHR(Path(CAN_DEVICE).stat().st_mode)
    except OSError:
        fixed_can_device = False
    listener_result = run(["ss", "-lntp"], required=False)
    listeners = listener_result.stdout.decode("utf-8", "replace") if listener_result is not None and listener_result.returncode == 0 else ""
    checks = {
        "host_is_lyra": host,
        "legacy_monolith_is_active": api.get("LoadState") == "loaded" and api.get("ActiveState") == "active" and pid.isdigit() and int(pid) > 0 and "gimbal_control_api.py" in api_exec and "api_facade" not in api_exec,
        "split_control_core_is_inactive": control.get("LoadState") in {"loaded", "not-found"} and control.get("ActiveState") != "active" and all(unit.get("LoadState") in {"loaded", "not-found"} and unit.get("ActiveState") != "active" for unit in legacy_old),
        "no_imu_capture_active": idle_capture(),
        "fixed_can_device_is_present": fixed_can_device,
        "can_device_has_no_foreign_owner": True,
        "release_root_is_managed": managed_directory(ROOT, os.getuid()) and managed_directory(RELEASES, os.getuid()) and CURRENT.is_symlink() and CURRENT.resolve(strict=True).is_relative_to(RELEASES.resolve(strict=True)),
        "release_destination_is_unused": not (RELEASES / f"control-runtime-{rid[:12]}").exists(),
        "phase1_archive_root_is_real_and_user_writable": (
            ARCHIVE_ROOT.is_dir()
            and not ARCHIVE_ROOT.is_symlink()
            and os.access(ARCHIVE_ROOT, os.W_OK, effective_ids=True)
            and api.get("User") == "chenliangyu"
        ),
        "runtime_dropin_is_absent_or_managed": (not DROPIN.exists() and not DROPIN.is_symlink()) or (DROPIN.is_file() and not DROPIN.is_symlink() and DROPIN.read_bytes().startswith(DROPIN_MARKER)),
        "tailnet_api_listener_is_expected": f"{TAILNET_IP}:8765" in listeners and f"pid={pid}," in listeners,
        "tailnet_gate_is_available": (lambda result: result is not None and result.returncode == 1)(sudo("iptables", "-w", "-C", "INPUT", *FIREWALL_ARGS, required=False)),
        "panel_state_is_readable": panel.get("LoadState") == "loaded" and panel.get("ActiveState") in {"active", "inactive"},
        "systemd_state_is_readable": all(state.get("load") in {"loaded", "not-found"} for state in all_units.values()),
        "gpio17_pin_readback_low": gpio17_is_low(status),
        "privileged_execution_available": (lambda result: result is not None and result.returncode == 0)(sudo("true", required=False)),
    }
    checks.update(api_safety_checks(status))
    checks["motion_speed_ladder_idle"] = legacy_speed_ladder_terminal_check(status)
    holders, holders_known = can_holders()
    holders_allowed, holder_roles = running_api_can_holders(holders, pid)
    checks["can_device_has_no_foreign_owner"] = holders_known and holders_allowed
    evidence = {
        "hostname": socket.gethostname(),
        "api_unit": api,
        "panel_unit": panel,
        "control_unit": control,
        "can_device": CAN_DEVICE,
        "can_holders": sorted(holders),
        "can_holder_roles": holder_roles,
        "current_release": str(CURRENT.resolve()) if CURRENT.exists() else None,
        "gpio17": g.get("motor_power"),
        "experiment": g.get("experiment"),
        "imu": g.get("imu"),
        "dropin": str(DROPIN),
        "phase1_archive_root": str(ARCHIVE_ROOT),
        "api_service_user": api.get("User"),
        "api_archive_write_policy_before_release": api.get("ReadWritePaths"),
    }
    return {"status": "success" if all(checks.values()) else "refused", "passed": all(checks.values()), "checks": checks, "evidence": evidence}

def firewall_present():
    result = sudo("iptables", "-w", "-C", "INPUT", *FIREWALL_ARGS, required=False)
    if result is None:
        raise RuntimeError("Tailnet ingress gate state is unknown")
    if result.returncode == 0:
        return True
    if result.returncode == 1:
        return False
    raise RuntimeError("Tailnet ingress gate readback failed")

def gate_tailnet(enable):
    if enable:
        if firewall_present(): raise RuntimeError("refusing to adopt a pre-existing API firewall gate")
        sudo("iptables", "-w", "-I", "INPUT", "1", *FIREWALL_ARGS)
        if not firewall_present(): raise RuntimeError("could not verify the temporary tailnet API gate")
    elif firewall_present():
        sudo("iptables", "-w", "-D", "INPUT", *FIREWALL_ARGS)
        if firewall_present(): raise RuntimeError("temporary tailnet API gate removal was not confirmed")

def check_release_runtime(rid, commit, hashes, *, baseline=None):
    status = api_status()
    g = api_gimbal(status)
    unit = systemd(API_UNIT)
    pid = unit.get("MainPID", "0")
    try: identity = g.get("runtime_release") if isinstance(g.get("runtime_release"), dict) else {}
    except AttributeError: identity = {}
    motion = g.get("motion_control") if isinstance(g.get("motion_control"), dict) else {}
    axes = motion.get("axes") if isinstance(motion.get("axes"), dict) else {}
    tilt = g.get("axes", [])
    tilt = next((axis for axis in tilt if isinstance(axis, dict) and axis.get("node_id") == 2), {})
    expected_artifacts = {str(CURRENT.resolve() / path): digest for path, digest in hashes.items()}
    reported_artifacts = identity.get("artifacts") if isinstance(identity.get("artifacts"), dict) else {}
    holders, holders_known = can_holders()
    holders_allowed, holder_roles = running_api_can_holders(holders, pid)
    dropin_bytes = DROPIN.read_bytes() if DROPIN.is_file() and not DROPIN.is_symlink() else None
    age = g.get("status_age_seconds")
    fresh = isinstance(age, (int, float)) and not isinstance(age, bool) and 0 <= age < 3.0
    experiment = g.get("experiment") if isinstance(g.get("experiment"), dict) else {}
    power = g.get("motor_power") if isinstance(g.get("motor_power"), dict) else {}
    services = service_snapshot()
    listener_result = run(["ss", "-lntp"], required=False)
    listeners = listener_result.stdout.decode("utf-8", "replace") if listener_result is not None and listener_result.returncode == 0 else ""
    checks = {
        "api_service_active": unit.get("LoadState") == "loaded" and unit.get("ActiveState") == "active" and pid.isdigit() and int(pid) > 0,
        "current_release_matches": CURRENT.is_symlink() and CURRENT.resolve() == (RELEASES / f"control-runtime-{rid[:12]}").resolve(),
        "process_release_matches": unit.get("ActiveState") == "active" and Path(f"/proc/{pid}/cwd").resolve() == (RELEASES / f"control-runtime-{rid[:12]}").resolve(),
        "loaded_artifact_hashes_match": identity.get("release_id") == rid and identity.get("process_id") == (int(pid) if pid.isdigit() else None) and reported_artifacts == expected_artifacts,
        "api_status_ready": status.get("status") == "ok" and fresh and experiment.get("state") in {"idle", "complete", "completed", "cancelled", "failed"} and power.get("enabled") is False,
        "phase1_archive_write_access_is_active": phase1_archive_write_access_ready(unit, dropin_bytes),
        "realtime_priority_limit_is_active": realtime_priority_limit_ready(unit, dropin_bytes, proc_text(pid, "limits")),
        "api_kill_mode_is_control_group": control_group_kill_mode_ready(unit, dropin_bytes),
        "tilt_ratio_is_four_to_one": tilt.get("platform_scale_configured") is True and tilt.get("gear_reduction_ratio_motor_rev_per_platform_rev") == 4.0,
        "planned_position_mode_is_100hz": motion.get("requested_update_rate_hz") == 100 and set(axes) == {"1", "2"} and axes.get("2", {}).get("gear_reduction_ratio_motor_rev_per_platform_rev") == 4.0,
        "motor_power_gpio17_unchanged": power.get("physical_level") == 0 and power.get("enabled") is False,
        "gpio17_pin_readback_low": gpio17_is_low(status),
        "can_device_has_no_foreign_owner": holders_known and holders_allowed,
        "systemd_state_is_readable": all(state.get("load") in {"loaded", "not-found"} for state in services.values()),
        "tailnet_api_listener_is_expected": f"{TAILNET_IP}:8765" in listeners and f"pid={pid}," in listeners,
    }
    now = services
    if baseline is None:
        candidates = []
        if BACKUPS.is_dir():
            for path in BACKUPS.glob(f"*-{rid[:12]}.json"):
                try:
                    info = path.lstat()
                    if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or info.st_uid != os.getuid() or stat.S_IMODE(info.st_mode) != 0o600:
                        continue
                    record = json.loads(path.read_text())
                except (OSError, ValueError): continue
                if verify_seal(record, "backup_sha256") and record.get("release_id") == rid:
                    candidates.append(record)
        baseline = candidates[0].get("services_before") if len(candidates) == 1 else None
    if not isinstance(baseline, dict):
        checks["panel_service_restored"] = False
        checks["imu_observer_unchanged"] = False
        checks["imu_observer_ready"] = False
        checks["other_services_unchanged"] = False
    else:
        old_panel_active = baseline.get(PANEL_UNIT, {}).get("active")
        checks["panel_service_restored"] = now[PANEL_UNIT]["active"] == old_panel_active
        checks["imu_observer_unchanged"] = same_service_state(
            now[IMU_UNIT], baseline.get(IMU_UNIT), process_may_restart=True
        )
        checks["imu_observer_ready"] = (
            baseline.get(IMU_UNIT, {}).get("active") != "active" or imu_observer_ready(status)
        )
        ignored = {API_UNIT, PANEL_UNIT, IMU_UNIT}
        checks["other_services_unchanged"] = all(now[key] == value for key, value in baseline.items() if key not in ignored)
    return {"status": "success" if all(checks.values()) else "failed", "passed": all(checks.values()), "release_id": rid, "source_commit": commit, "checks": checks, "process": identity, "services": now, "api_status": g, "can_holder_roles": holder_roles, "rollback_supported": True}

def seal(value, key):
    record = dict(value)
    record[key] = hashlib.sha256(json.dumps({k:v for k,v in record.items() if k != key}, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    return record

def runtime_manifest(rid, commit, hashes, new_dir, published_at):
    expected = {str(new_dir / path): digest for path, digest in hashes.items()}
    return seal({
        "schema":"pan-tilt-gimbal.runtime-artifacts.v1",
        "component":"gimbal-control-runtime",
        "release_id":rid,
        "source_commit":commit,
        "adapter_version":ADAPTER_VERSION,
        "published_at_utc":published_at,
        "artifacts":expected,
    }, "manifest_sha256")

def verify_seal(value, key):
    supplied = value.get(key)
    if not isinstance(supplied, str): return False
    expected = hashlib.sha256(json.dumps({k:v for k,v in value.items() if k != key}, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    return supplied == expected

def atomic_link(destination):
    tmp = ROOT / f".current-{os.getpid()}.tmp"
    if tmp.exists() or tmp.is_symlink(): raise RuntimeError("temporary current link already exists")
    os.symlink(str(destination), tmp)
    os.replace(tmp, CURRENT)

def wait_unit(unit, active, timeout=20):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        current = systemd(unit).get("ActiveState")
        if (current == "active") == active: return True
        time.sleep(0.1)
    return False

def wait_api(timeout=20):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        payload = api_status()
        if payload.get("status") == "ok": return payload
        time.sleep(0.2)
    return {}

def validated_archive(data, hashes):
    result = {}
    with tarfile.open(fileobj=__import__("io").BytesIO(data), mode="r:") as archive:
        members = archive.getmembers()
        if {member.name for member in members} != set(ARTIFACTS) or any(not member.isfile() for member in members):
            raise RuntimeError("runtime archive differs from the exact reviewed artifact list")
        for member in members:
            path = PurePosixPath(member.name)
            if path.is_absolute() or any(part in {"", ".", ".."} for part in path.parts):
                raise RuntimeError("runtime archive contains an unsafe path")
            stream = archive.extractfile(member)
            if stream is None: raise RuntimeError("runtime archive member cannot be read")
            content = stream.read()
            if hashlib.sha256(content).hexdigest() != hashes[member.name]:
                raise RuntimeError("runtime archive hash mismatch: " + member.name)
            result[member.name] = content
    return result

def remove_python_bytecode(root):
    for current, directories, _files in os.walk(root, topdown=True, followlinks=False):
        for name in tuple(directories):
            if name != "__pycache__": continue
            path = Path(current) / name
            if path.is_symlink(): path.unlink()
            else: shutil.rmtree(path)
            directories.remove(name)

def write_staged_artifact(root, relative_path, content):
    relative = PurePosixPath(relative_path)
    parent = root
    for part in relative.parts[:-1]:
        parent = parent / part
        try:
            info = parent.lstat()
        except FileNotFoundError:
            # A restructured release adds package directories the copied release does not have yet.
            parent.mkdir()
            parent.chmod(0o755)
            info = parent.lstat()
        if not stat.S_ISDIR(info.st_mode) or stat.S_ISLNK(info.st_mode):
            raise RuntimeError("staged artifact parent is not a real directory: " + relative_path)
    destination = parent / relative.parts[-1]
    try:
        existing = destination.lstat()
    except FileNotFoundError:
        existing = None
    if existing is not None and (not stat.S_ISREG(existing.st_mode) or stat.S_ISLNK(existing.st_mode)):
        raise RuntimeError("staged artifact is not a regular file: " + relative_path)
    descriptor, temporary_name = tempfile.mkstemp(prefix="." + destination.name + ".", suffix=".tmp", dir=parent)
    temporary = Path(temporary_name)
    try:
        os.fchmod(descriptor, 0o644)
        with os.fdopen(descriptor, "wb") as stream:
            descriptor = -1
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, destination)
        directory_fd = os.open(parent, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
        try: os.fsync(directory_fd)
        finally: os.close(directory_fd)
    finally:
        if descriptor >= 0: os.close(descriptor)
        temporary.unlink(missing_ok=True)

def restore_previous(backup, rid):
    backup_path = Path(backup)
    try:
        backup_info = backup_path.lstat()
        backup_root_info = BACKUPS.lstat()
    except OSError as error:
        raise RuntimeError("rollback backup or managed backup directory is unavailable") from error
    if (
        not stat.S_ISREG(backup_info.st_mode)
        or backup_info.st_nlink != 1
        or backup_info.st_uid != os.getuid()
        or stat.S_IMODE(backup_info.st_mode) != 0o600
        or not stat.S_ISDIR(backup_root_info.st_mode)
        or backup_root_info.st_uid != os.getuid()
        or stat.S_IMODE(backup_root_info.st_mode) & 0o077
        or backup_path.is_symlink()
        or not backup_path.resolve().is_relative_to(BACKUPS.resolve())
    ):
        raise RuntimeError("rollback backup path is outside the managed directory")
    record = json.loads(backup_path.read_text())
    if not verify_seal(record, "backup_sha256") or record.get("release_id") != rid:
        raise RuntimeError("rollback backup is invalid or belongs to another release")
    expected_current = (RELEASES / f"control-runtime-{rid[:12]}").resolve(strict=True)
    if not CURRENT.is_symlink() or CURRENT.resolve(strict=True) != expected_current:
        raise RuntimeError("current release changed since the recorded deployment")
    live = api_status()
    if not gpio17_is_low(live): raise RuntimeError("rollback requires GPIO17 read back low")
    if not all(api_safety_checks(live).values()) or not idle_capture():
        raise RuntimeError("rollback requires an idle API, speed lease, planned controller, and IMU capture")
    old = Path(record["previous_release"]).resolve(strict=True)
    if not old.is_relative_to(RELEASES.resolve(strict=True)): raise RuntimeError("saved prior release escaped the managed release root")
    services_before = service_snapshot()
    panel_before = systemd(PANEL_UNIT)
    if panel_before.get("LoadState") != "loaded" or panel_before.get("ActiveState") not in {"active", "inactive"}:
        raise RuntimeError("panel service state cannot be confirmed for rollback")
    if services_before.get(IMU_UNIT, {}).get("load") != "loaded" or services_before.get(IMU_UNIT, {}).get("active") not in {"active", "inactive"}:
        raise RuntimeError("IMU observer service state cannot be confirmed for rollback")
    panel_was_active = panel_before.get("ActiveState") == "active"
    imu_was_active = services_before[IMU_UNIT]["active"] == "active"
    gated = False
    try:
        gate_tailnet(True); gated = True
        if panel_was_active:
            sudo("systemctl", "stop", PANEL_UNIT, timeout=30)
            if not wait_unit(PANEL_UNIT, False, 10): raise RuntimeError("operator panel did not stop for rollback")
        live = api_status()
        if not gpio17_is_low(live) or not all(api_safety_checks(live).values()) or not idle_capture():
            raise RuntimeError("API, GPIO17, motion, or IMU capture state changed after rollback ingress gate")
        sudo("systemctl", "stop", API_UNIT, timeout=100)
        if not wait_unit(API_UNIT, False, 10): raise RuntimeError("API service did not stop for rollback")
        holders, holders_known = can_holders()
        if not holders_known or holders: raise RuntimeError("CAN device still has an owner or cannot be read during rollback: " + ",".join(sorted(holders)))
        atomic_link(old)
        if record.get("prior_dropin_exists"):
            prior = base64.b64decode(record["prior_dropin_b64"], validate=True)
            install_managed_dropin(prior, rid + "-rollback")
        else:
            sudo("rm", "-f", str(DROPIN))
        sudo("rm", "-f", str(MANIFEST_ROOT / f"{rid}.json"))
        sudo("systemctl", "daemon-reload")
        sudo("systemctl", "start", API_UNIT, timeout=30)
        if not wait_unit(API_UNIT, True, 20) or not wait_api(): raise RuntimeError("previous API did not recover after rollback")
        if imu_was_active:
            sudo("systemctl", "start", IMU_UNIT, timeout=30)
            if not wait_unit(IMU_UNIT, True, 20) or not wait_imu_observer(): raise RuntimeError("IMU observer did not recover after rollback")
        if panel_was_active:
            sudo("systemctl", "start", PANEL_UNIT, timeout=30)
            if not wait_unit(PANEL_UNIT, True, 20): raise RuntimeError("operator panel did not recover after rollback")
        if not gpio17_is_low(api_status()): raise RuntimeError("GPIO17 changed during rollback")
        gate_tailnet(False); gated = False
        return {"status":"rolled_back", "release_id":rid, "previous_release":str(old), "rollback_supported":True, "gpio17_unchanged":True, "gpio17_or_can_commands_sent":False, "imu_observer_restored":True}
    except Exception:
        if imu_was_active and systemd(IMU_UNIT).get("ActiveState") != "active" and wait_unit(API_UNIT, True, 5):
            sudo("systemctl", "start", IMU_UNIT, timeout=30, required=False)
        imu_restored = (not imu_was_active) or (
            wait_unit(IMU_UNIT, True, 10) and wait_imu_observer(timeout=10)
        )
        if (
            gated
            and wait_unit(API_UNIT, True, 5)
            and api_status().get("status") == "ok"
            and ((not panel_was_active) or wait_unit(PANEL_UNIT, True, 5))
            and imu_restored
        ):
            gate_tailnet(False)
        raise

def install_managed_dropin(content, suffix):
    dropdir = DROPIN.parent
    sudo("mkdir", "-p", str(dropdir))
    fd, tmp_name = tempfile.mkstemp(prefix="gimbal-release-dropin-")
    try:
        with os.fdopen(fd, "wb") as stream: stream.write(content)
        remote_tmp = dropdir / f".90-control-runtime-release.{suffix}.tmp"
        sudo("install", "-o", "root", "-g", "root", "-m", "0644", tmp_name, str(remote_tmp))
        sudo("mv", "-f", str(remote_tmp), str(DROPIN))
    finally:
        Path(tmp_name).unlink(missing_ok=True)

def apply(rid, commit, hashes, data):
    candidate_files = validated_archive(data, hashes)
    initial = preflight(rid, commit, hashes)
    if not initial["passed"]: return {"status":"refused", "checks":initial["checks"], "evidence":initial["evidence"]}
    original_link = CURRENT.resolve(strict=True)
    before_services = service_snapshot()
    expected_pid = initial["evidence"]["api_unit"].get("MainPID")
    if before_services[API_UNIT]["pid"] != expected_pid or before_services[PANEL_UNIT]["active"] != initial["evidence"]["panel_unit"].get("ActiveState"):
        raise RuntimeError("API or panel service state changed after preflight")
    old_dropin_exists = DROPIN.exists()
    old_dropin = DROPIN.read_bytes() if old_dropin_exists else b""
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    new_dir = RELEASES / f"control-runtime-{rid[:12]}"
    backup_path = BACKUPS / f"{stamp}-{rid[:12]}.json"
    if new_dir.exists() or backup_path.exists(): raise RuntimeError("release destination or rollback record already exists")
    record = seal({"schema":"pan-tilt-gimbal-control-runtime-backup.v1", "release_id":rid, "source_commit":commit, "created_at_utc":datetime.now(timezone.utc).isoformat(), "previous_release":str(original_link), "prior_dropin_exists":old_dropin_exists, "prior_dropin_b64":base64.b64encode(old_dropin).decode() if old_dropin_exists else None, "prior_dropin_sha256":hashlib.sha256(old_dropin).hexdigest() if old_dropin_exists else None, "panel_was_active":before_services[PANEL_UNIT]["active"] == "active", "services_before":before_services}, "backup_sha256")
    BACKUPS.mkdir(mode=0o700, parents=True, exist_ok=True)
    backup_root_info = BACKUPS.lstat()
    if not stat.S_ISDIR(backup_root_info.st_mode) or backup_root_info.st_uid != os.getuid() or stat.S_IMODE(backup_root_info.st_mode) & 0o077:
        raise RuntimeError("rollback backup directory is not private and user-owned")
    fd = os.open(backup_path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        json.dump(record, stream, sort_keys=True)
        stream.flush()
        os.fsync(stream.fileno())
    backup_dir_fd = os.open(BACKUPS, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0))
    try: os.fsync(backup_dir_fd)
    finally: os.close(backup_dir_fd)
    gated = False
    panel_stopped = False
    api_stopped = False
    switched = False
    manifest_path = MANIFEST_ROOT / f"{rid}.json"
    dropin = control_runtime_dropin(rid, manifest_path)
    try:
        gate_tailnet(True); gated = True
        if before_services[PANEL_UNIT]["active"] == "active":
            sudo("systemctl", "stop", PANEL_UNIT, timeout=30)
            panel_stopped = True
            if not wait_unit(PANEL_UNIT, False, 10): raise RuntimeError("operator panel did not stop")
        fresh = api_status()
        fresh_checks = api_safety_checks(fresh)
        fresh_unit = systemd(API_UNIT)
        holders, holders_known = can_holders()
        before_pid = initial["evidence"]["api_unit"].get("MainPID")
        holders_allowed, holder_roles = running_api_can_holders(holders, before_pid)
        if (
            CURRENT.resolve(strict=True) != original_link
            or fresh_unit.get("ActiveState") != "active"
            or fresh_unit.get("MainPID") != before_pid
            or not all(fresh_checks.values())
            or not idle_capture()
            or not holders_known
            or not holders_allowed
            or not gpio17_is_low(fresh)
        ):
            raise RuntimeError("live release, API, GPIO17, capture, or CAN-owner state changed after ingress gate: " + json.dumps(holder_roles, sort_keys=True))
        sudo("systemctl", "stop", API_UNIT, timeout=100)
        api_stopped = True
        if not wait_unit(API_UNIT, False, 10): raise RuntimeError("legacy CAN owner did not stop")
        deadline = time.monotonic() + 5
        holders, holders_known = set(), False
        while time.monotonic() < deadline:
            holders, holders_known = can_holders()
            if holders_known and not holders: break
            time.sleep(0.1)
        if not holders_known or holders: raise RuntimeError("CANable is still open or unreadable after the legacy owner stopped: " + ",".join(sorted(holders)))
        shutil.copytree(original_link, new_dir, symlinks=True)
        remove_python_bytecode(new_dir)
        for retired in RETIRED_ARTIFACTS:
            (new_dir / retired).unlink(missing_ok=True)
        for path, content in candidate_files.items():
            write_staged_artifact(new_dir, path, content)
        for path, digest in hashes.items():
            if hashlib.sha256((new_dir / path).read_bytes()).hexdigest() != digest: raise RuntimeError("staged artifact hash mismatch: " + path)
        if manifest_path.exists() or manifest_path.is_symlink(): raise RuntimeError("runtime artifact manifest already exists")
        manifest = runtime_manifest(
            rid,
            commit,
            hashes,
            new_dir,
            datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z"),
        )
        manifest_bytes = (json.dumps(manifest, sort_keys=True, separators=(",", ":")) + "\n").encode()
        fd, local_manifest = tempfile.mkstemp(prefix="gimbal-runtime-manifest-")
        try:
            with os.fdopen(fd, "wb") as stream: stream.write(manifest_bytes)
            sudo("install", "-D", "-o", "root", "-g", "root", "-m", "0644", local_manifest, str(manifest_path))
        finally: Path(local_manifest).unlink(missing_ok=True)
        atomic_link(new_dir); switched = True
        install_managed_dropin(dropin, rid[:12])
        sudo("systemctl", "daemon-reload")
        sudo("systemctl", "start", API_UNIT, timeout=30)
        if not wait_unit(API_UNIT, True, 20) or not wait_api(): raise RuntimeError("new monolithic API did not become healthy")
        if before_services[IMU_UNIT]["active"] == "active":
            sudo("systemctl", "start", IMU_UNIT, timeout=30)
            if not wait_unit(IMU_UNIT, True, 20) or not wait_imu_observer(): raise RuntimeError("IMU observer did not recover after the API restart")
        new_api = systemd(API_UNIT)
        if panel_stopped and record["panel_was_active"]:
            sudo("systemctl", "start", PANEL_UNIT, timeout=30)
            if not wait_unit(PANEL_UNIT, True, 20): raise RuntimeError("operator panel did not recover")
        checks = check_release_runtime(rid, commit, hashes, baseline=before_services)
        if not checks["passed"]: raise RuntimeError("post-panel runtime verification failed: " + json.dumps(checks["checks"], sort_keys=True))
        gate_tailnet(False); gated = False
        checks = check_release_runtime(rid, commit, hashes, baseline=before_services)
        if not checks["passed"]: raise RuntimeError("post-gate runtime verification failed: " + json.dumps(checks["checks"], sort_keys=True))
        return {"status":"success", "release_id":rid, "source_commit":commit, "checks":checks["checks"], "process":checks["process"], "can_holder_roles":checks["can_holder_roles"], "services_before":before_services, "services_after":checks["services"], "backup_directory":str(backup_path), "rollback_supported":True, "gpio17_or_can_commands_sent":False, "api_pid":new_api.get("MainPID"), "panel_restored":True}
    except Exception as exc:
        recovery = {"api_restored":False, "panel_restored":False, "imu_observer_restored":False, "firewall_gate_removed":False}
        try:
            if switched and not gated:
                gate_tailnet(True)
                gated = True
            if switched:
                current = CURRENT.resolve() if CURRENT.exists() else None
                if current == new_dir.resolve():
                    if not gpio17_is_low(api_status()):
                        raise RuntimeError("GPIO17 is no longer confirmed low; leaving the current release and ingress gate unchanged")
                    live_dropin = DROPIN.read_bytes() if DROPIN.is_file() and not DROPIN.is_symlink() else None
                    if live_dropin != dropin:
                        raise RuntimeError("managed systemd drop-in changed during recovery; refusing to overwrite it")
                    sudo("systemctl", "stop", API_UNIT, timeout=100, required=False)
                    if not wait_unit(API_UNIT, False, 10): raise RuntimeError("new API owner did not stop during recovery")
                    holders, holders_known = can_holders()
                    if not holders_known or holders: raise RuntimeError("CAN device ownership is uncertain during recovery")
                    atomic_link(original_link)
                elif current != original_link:
                    raise RuntimeError("current release changed during recovery; refusing to overwrite it")
                if old_dropin_exists:
                    install_managed_dropin(old_dropin, rid[:12] + "-recovery")
                else:
                    sudo("rm", "-f", str(DROPIN), required=False)
                sudo("rm", "-f", str(MANIFEST_ROOT / f"{rid}.json"), required=False)
                sudo("systemctl", "daemon-reload", required=False)
            api_state = systemd(API_UNIT).get("ActiveState")
            if api_stopped or api_state in {"inactive", "failed"}:
                sudo("systemctl", "start", API_UNIT, timeout=30, required=False)
            elif api_state != "active":
                raise RuntimeError("API service state is unknown during recovery; leaving Tailnet ingress gated")
            recovery["api_restored"] = wait_unit(API_UNIT, True, 20) and bool(wait_api())
            if record["services_before"][IMU_UNIT]["active"] == "active" and recovery["api_restored"]:
                if systemd(IMU_UNIT).get("ActiveState") != "active":
                    sudo("systemctl", "start", IMU_UNIT, timeout=30, required=False)
                recovery["imu_observer_restored"] = wait_unit(IMU_UNIT, True, 20) and wait_imu_observer()
            else:
                recovery["imu_observer_restored"] = systemd(IMU_UNIT).get("ActiveState") == record["services_before"][IMU_UNIT]["active"]
            if panel_stopped and record["panel_was_active"]:
                sudo("systemctl", "start", PANEL_UNIT, timeout=30, required=False)
            recovery["panel_restored"] = (not record["panel_was_active"]) or wait_unit(PANEL_UNIT, True, 20)
            if recovery["api_restored"] and recovery["panel_restored"] and recovery["imu_observer_restored"] and gated:
                gate_tailnet(False); gated = False
                recovery["firewall_gate_removed"] = True
        except Exception as recovery_exc:
            recovery["error"] = str(recovery_exc)
        return {"status":"failed", "error":str(exc), "recovery":recovery, "backup_directory":str(backup_path), "firewall_gate_left_in_place":gated, "gpio17_or_can_commands_sent":False}

def verify(rid, commit, hashes):
    return check_release_runtime(rid, commit, hashes)

def main():
    args = sys.argv[1:]
    if len(args) < 3: raise RuntimeError("remote adapter expects mode, release id, and source commit")
    mode, rid, commit = args[:3]
    if mode not in {"preflight", "apply", "verify", "rollback", "recover"} or not re.fullmatch(r"[0-9a-f]{64}", rid) or not re.fullmatch(r"(?:[0-9a-f]{40}|[0-9a-f]{64})", commit):
        raise RuntimeError("invalid operation or release identity")
    hashes = {}
    backup = None
    rest = args[3:]
    if "--backup" in rest:
        index = rest.index("--backup")
        if index + 1 >= len(rest): raise RuntimeError("rollback backup path is missing")
        backup = rest[index + 1]
        rest = rest[:index] + rest[index + 2:]
    for item in rest:
        path, sep, digest = item.partition("=")
        if not sep or path not in ARTIFACTS or not re.fullmatch(r"[0-9a-f]{64}", digest) or path in hashes: raise RuntimeError("invalid runtime artifact argument")
        hashes[path] = digest
    if mode == "rollback":
        if hashes or not backup: raise RuntimeError("rollback requires its backup and does not accept artifacts")
    elif mode == "recover":
        if tuple(hashes) != RECOVERY_ARTIFACTS:
            raise RuntimeError("recovery requires the exact known pre-T_ref artifact set")
        identity = hashlib.sha256()
        identity.update(f"source_commit={commit}\n".encode())
        for path in RECOVERY_ARTIFACTS: identity.update(f"{path}={hashes[path]}\n".encode())
        if identity.hexdigest() != rid: raise RuntimeError("failed-apply recovery id does not match its manifest")
    else:
        if tuple(hashes) != ARTIFACTS: raise RuntimeError("runtime artifact set or ordering differs from reviewed list")
        identity = hashlib.sha256()
        identity.update(f"source_commit={commit}\n".encode())
        for path in ARTIFACTS: identity.update(f"{path}={hashes[path]}\n".encode())
        if identity.hexdigest() != rid: raise RuntimeError("release id does not match the artifact hashes")
    lock_fd = os.open(LOCK, os.O_CREAT | os.O_RDWR | getattr(os, "O_NOFOLLOW", 0), 0o600)
    try:
        fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if mode == "preflight": result = preflight(rid, commit, hashes)
        elif mode == "verify": result = verify(rid, commit, hashes)
        elif mode == "apply": result = apply(rid, commit, hashes, sys.stdin.buffer.read())
        elif mode == "recover": result = recover_failed_apply(rid, commit, hashes)
        else:
            if not backup: raise RuntimeError("rollback requires its recorded backup directory")
            result = restore_previous(backup, rid)
    finally:
        os.close(lock_fd)
    print(json.dumps(result, sort_keys=True, separators=(",", ":")))
    return adapter_exit_code(result)

try:
    raise SystemExit(main())
except Exception as error:
    print(json.dumps({"status":"error", "error":f"{type(error).__name__}: {error}"}, sort_keys=True, separators=(",", ":")))
    raise SystemExit(2)
'''

RETIRED_ARTIFACT_PATHS = (
    "src/gimbalctl/motion_speed_ladder_runtime.py",
    "src/gimbalctl/motion_duration_study_runtime.py",
    "src/gimbalctl/motion.py",
    "src/gimbalctl/auto_return_encoder_capture.py",
    "src/gimbalctl/axis_calibration.py",
    "src/gimbalctl/axis_planner.py",
    "src/gimbalctl/axis_position_state.py",
    "src/gimbalctl/can_owner_runtime.py",
    "src/gimbalctl/can_rx_dispatcher.py",
    "src/gimbalctl/can_tx_scheduler.py",
    "src/gimbalctl/coordinated_path_planning.py",
    "src/gimbalctl/coordinated_planner.py",
    "src/gimbalctl/coordinated_retarget.py",
    "src/gimbalctl/encoder_feedback.py",
    "src/gimbalctl/encoder_velocity.py",
    "src/gimbalctl/f5_feedforward.py",
    "src/gimbalctl/f5_pacer.py",
    "src/gimbalctl/f5_pacer_stream.py",
    "src/gimbalctl/gimbal_can.py",
    "src/gimbalctl/gimbal_sweep.py",
    "src/gimbalctl/gimbal_sweep_runtime.py",
    "src/gimbalctl/gpio.py",
    "src/gimbalctl/monolithic_can_owner_control.py",
    "src/gimbalctl/motion_axis_profiles.py",
    "src/gimbalctl/motion_duration_study_archive.py",
    "src/gimbalctl/motion_feedback_cycle.py",
    "src/gimbalctl/motion_feedback_cycle_capture.py",
    "src/gimbalctl/motion_profiles.py",
    "src/gimbalctl/motion_runtime.py",
    "src/gimbalctl/motion_snapshot.py",
    "src/gimbalctl/motion_speed_ladder_archive.py",
    "src/gimbalctl/motion_trace.py",
    "src/gimbalctl/motion_types.py",
    "src/gimbalctl/mutation_idempotency.py",
    "src/gimbalctl/operator_motion_path.py",
    "src/gimbalctl/phase1_candidate_control.py",
    "src/gimbalctl/phase1_candidate_session.py",
    "src/gimbalctl/phase1_study_application.py",
    "src/gimbalctl/phase1_study_archive.py",
    "src/gimbalctl/phase1_study_archive_reader.py",
    "src/gimbalctl/phase1_study_archive_sealing.py",
    "src/gimbalctl/phase1_study_archive_verification.py",
    "src/gimbalctl/phase1_study_capture_session.py",
    "src/gimbalctl/phase1_study_control.py",
    "src/gimbalctl/phase1_study_coordinator.py",
    "src/gimbalctl/phase1_study_coordinator_contracts.py",
    "src/gimbalctl/phase1_study_encoder_capture.py",
    "src/gimbalctl/phase1_study_encoder_evidence.py",
    "src/gimbalctl/phase1_study_evidence_archive.py",
    "src/gimbalctl/phase1_study_evidence_archive_schema.py",
    "src/gimbalctl/phase1_study_evidence_reducer.py",
    "src/gimbalctl/phase1_study_evidence_session.py",
    "src/gimbalctl/phase1_study_evidence_window.py",
    "src/gimbalctl/phase1_study_motion_acceptance.py",
    "src/gimbalctl/phase1_study_path.py",
    "src/gimbalctl/phase1_study_rate_qualification.py",
    "src/gimbalctl/phase1_study_rate_workflow.py",
    "src/gimbalctl/phase1_study_search_policy.py",
    "src/gimbalctl/phase1_study_session_ports.py",
    "src/gimbalctl/phase1_study_session_recorder.py",
    "src/gimbalctl/phase1_study_tref_search.py",
    "src/gimbalctl/pointing_geometry.py",
    "src/gimbalctl/position_controller.py",
    "src/gimbalctl/position_coordinates.py",
    "src/gimbalctl/position_feedback.py",
    "src/gimbalctl/release_identity.py",
    "src/gimbalctl/speed_units.py",
    "src/gimbalctl/stationary_capture_preflight_evidence.py",
    "src/gimbalctl/stationary_capture_preflight_probe.py",
    "src/gimbalctl/stationary_encoder_capture.py",
    "src/gimbalctl/status_response_cache.py",
    "src/gimbalctl/trajectory_polynomial.py",
    "tools/can_bus_session.py",
    "tools/control_event_journal.py",
    "tools/encoder_auto_return_capture_routes.py",
    "tools/encoder_capture_coordinator.py",
    "tools/encoder_poll_capture_routes.py",
    "tools/monolithic_can_owner_adapter.py",
    "tools/motion_trace_capture.py",
    "tools/motor_power_service.py",
    "tools/phase1_candidate_api_adapter.py",
    "tools/phase1_candidate_capture.py",
    "tools/phase1_candidate_cleanup.py",
    "tools/phase1_candidate_evidence.py",
    "tools/phase1_candidate_feedback.py",
    "tools/phase1_candidate_operation.py",
    "tools/phase1_candidate_routes.py",
    "tools/phase1_candidate_service.py",
    "tools/phase1_candidate_window.py",
    "tools/phase1_rate_trial_operation.py",
    "tools/phase1_rate_trial_port.py",
    "tools/phase1_study_api_adapter.py",
    "tools/phase1_study_candidate_port.py",
    "tools/phase1_study_routes.py",
    "tools/phase1_study_service.py",
    "tools/position_command_writer.py",
    "tools/position_control_service.py",
    "tools/speed_lease_registry.py",
    "tools/speed_motion_trace.py",
)
_RETIRED_TUPLE_SOURCE = "(\n" + "".join(
    f"    {json.dumps(path)},\n" for path in RETIRED_ARTIFACT_PATHS
) + ")"
_ARTIFACT_TUPLE_SOURCE = "(\n" + "".join(
    f"    {json.dumps(path)},\n" for path in ARTIFACT_PATHS
) + ")"
REMOTE_SOURCE = _REMOTE_SOURCE_TEMPLATE.replace(
    "__CONTROL_RUNTIME_ARTIFACTS__", _ARTIFACT_TUPLE_SOURCE, 1
).replace("__CONTROL_RUNTIME_RETIRED_ARTIFACTS__", _RETIRED_TUPLE_SOURCE, 1)



class DeployError(RuntimeError):
    """A release adapter refused or failed a verified operation."""


def parse_artifacts(values: list[str]) -> dict[str, str]:
    artifacts: dict[str, str] = {}
    for value in values:
        path, separator, digest = value.partition("=")
        if not separator or path not in ARTIFACT_PATHS or not SHA256_RE.fullmatch(digest):
            raise DeployError("invalid or unapproved control-runtime artifact entry")
        if path in artifacts:
            raise DeployError("duplicate control-runtime artifact entry")
        artifacts[path] = digest
    if tuple(artifacts) != ARTIFACT_PATHS:
        raise DeployError("control-runtime artifacts differ from the exact reviewed file set")
    return artifacts


def parse_recovery_artifacts(values: list[str]) -> dict[str, str]:
    artifacts: dict[str, str] = {}
    for value in values:
        path, separator, digest = value.partition("=")
        if not separator or path not in RECOVERY_ARTIFACT_PATHS or not SHA256_RE.fullmatch(digest) or path in artifacts:
            raise DeployError("invalid or unapproved failed-apply recovery artifact entry")
        artifacts[path] = digest
    if tuple(artifacts) != RECOVERY_ARTIFACT_PATHS:
        raise DeployError("failed-apply recovery requires the exact known pre-T_ref artifact list")
    return artifacts


def recovery_release_identity(commit: str, hashes: dict[str, str]) -> str:
    if not COMMIT_RE.fullmatch(commit) or tuple(hashes) != RECOVERY_ARTIFACT_PATHS:
        raise DeployError("invalid failed-apply recovery release identity")
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    for path in RECOVERY_ARTIFACT_PATHS:
        if not SHA256_RE.fullmatch(hashes[path]):
            raise DeployError("invalid failed-apply recovery artifact SHA-256")
        digest.update(f"{path}={hashes[path]}\n".encode())
    return digest.hexdigest()


def release_identity(commit: str, hashes: dict[str, str]) -> str:
    if not COMMIT_RE.fullmatch(commit) or tuple(hashes) != ARTIFACT_PATHS:
        raise DeployError("invalid source commit or control-runtime artifact set")
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    for path in ARTIFACT_PATHS:
        if not SHA256_RE.fullmatch(hashes[path]):
            raise DeployError("invalid control-runtime artifact SHA-256")
        digest.update(f"{path}={hashes[path]}\n".encode())
    return digest.hexdigest()


def bundle_from_git(commit: str, hashes: dict[str, str]) -> bytes:
    stream = io.BytesIO()
    with tarfile.open(fileobj=stream, mode="w", format=tarfile.USTAR_FORMAT) as archive:
        for path in ARTIFACT_PATHS:
            result = subprocess.run(
                ["git", "show", f"{commit}:{path}"],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
            )
            if result.returncode:
                raise DeployError(f"committed runtime artifact is missing: {path}")
            data = result.stdout
            if hashlib.sha256(data).hexdigest() != hashes[path]:
                raise DeployError(f"committed runtime artifact hash mismatch: {path}")
            info = tarfile.TarInfo(path)
            info.size = len(data)
            info.mode = 0o644
            info.mtime = 0
            archive.addfile(info, io.BytesIO(data))
    return stream.getvalue()


def invoke_remote(mode: str, release_id: str, commit: str, hashes: dict[str, str], *, backup: str | None = None) -> dict[str, Any]:
    if mode == "rollback":
        if not backup or hashes:
            raise DeployError("control-runtime rollback requires only its recorded backup directory")
        arguments = [mode, release_id, commit, "--backup", backup]
    else:
        artifact_paths = RECOVERY_ARTIFACT_PATHS if mode == "recover" else ARTIFACT_PATHS
        if tuple(hashes) != artifact_paths:
            raise DeployError("control-runtime artifact set or ordering differs from the selected operation")
        arguments = [mode, release_id, commit, *(f"{path}={hashes[path]}" for path in artifact_paths)]
        if backup:
            arguments.extend(("--backup", backup))
    # compressed: the whole command line is one argument to the remote shell, capped at 128 KiB, and the plain base64 source grew to within 600 bytes of it
    encoded = base64.b64encode(zlib.compress(REMOTE_SOURCE.encode("utf-8"), 9)).decode("ascii")
    bootstrap = f"import base64,zlib;exec(compile(zlib.decompress(base64.b64decode('{encoded}')),'<gimbal-control-runtime-release>','exec'))"
    remote = "python3 -c " + shlex.quote(bootstrap) + " " + " ".join(shlex.quote(value) for value in arguments)
    payload = bundle_from_git(commit, hashes) if mode == "apply" else b""
    try:
        completed = subprocess.run(
            ["ssh", "-T", "-oBatchMode=yes", "-oConnectTimeout=8", TARGET, remote],
            input=payload,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=180 if mode in {"apply", "recover"} else 30,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        raise DeployError(f"Lyra control-runtime adapter could not run: {error}") from error
    stdout = completed.stdout.decode("utf-8", "replace").strip()
    stderr = completed.stderr.decode("utf-8", "replace").strip()
    try:
        result = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise DeployError(f"Lyra control-runtime adapter returned malformed JSON: {stderr or stdout}") from error
    if not isinstance(result, dict):
        raise DeployError("Lyra control-runtime adapter result must be a JSON object")
    allowed = {0, 1}
    if completed.returncode not in allowed:
        raise DeployError("Lyra control-runtime adapter failed: " + str(result.get("error") or stderr))
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("preflight", "apply", "verify", "rollback", "recover"))
    parser.add_argument("release_id")
    parser.add_argument("commit")
    parser.add_argument("artifacts", nargs="*")
    parser.add_argument("--backup")
    args = parser.parse_args(argv)
    if args.mode == "rollback":
        hashes = {}
        if args.artifacts:
            raise DeployError("rollback does not accept artifact hashes")
    elif args.mode == "recover":
        hashes = parse_recovery_artifacts(args.artifacts)
        if recovery_release_identity(args.commit, hashes) != args.release_id:
            raise DeployError("recovery release id does not match the exact failed manifest")
    else:
        hashes = parse_artifacts(args.artifacts)
        if release_identity(args.commit, hashes) != args.release_id:
            raise DeployError("release id does not match the supplied source commit and artifacts")
    result = invoke_remote(args.mode, args.release_id, args.commit, hashes, backup=args.backup)
    print(json.dumps(result, ensure_ascii=False, sort_keys=True, separators=(",", ":")))
    successful_status = result.get("status") in {"success", "rolled_back"} or (
        args.mode == "recover" and result.get("status") == "recovered"
    )
    return 0 if result.get("passed") is True or successful_status else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except DeployError as error:
        print(json.dumps({"status": "error", "error": str(error)}, ensure_ascii=False))
        raise SystemExit(2)
