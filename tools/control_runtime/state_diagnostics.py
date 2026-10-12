"""System health and IMU observer status diagnostics."""

from __future__ import annotations

import json
import math
import os
import re
import shutil
import subprocess
import time
from pathlib import Path
from typing import Any

from control_runtime.state_constants import (
    IMU_STREAM_HZ_CHOICES,
    IMU_OBSERVER_STATUS_MAX_BYTES,
    IMU_OBSERVER_STATUS_PATH,
    IMU_OBSERVER_STATUS_STALE_SECONDS,
)


def _command_text(command: list[str], *, timeout: float = 1.0) -> str | None:
    try:
        result = subprocess.run(
            command,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    if result.returncode != 0:
        return None
    return (result.stdout or "").strip()


def _read_system_health() -> dict[str, Any]:
    """Read cheap host-health signals without touching GPIO or CAN."""

    payload: dict[str, Any] = {
        "temperature_c": None,
        "load_1m": None,
        "load_5m": None,
        "load_15m": None,
        "uptime_seconds": None,
        "throttled_raw": None,
        "undervoltage_now": None,
        "undervoltage_ever": None,
        "throttled_now": None,
        "throttled_ever": None,
        "tailscale_backend": None,
        "tailscale_ips": [],
        "interfaces": {},
        "warnings": [],
    }
    try:
        payload["uptime_seconds"] = round(float(Path("/proc/uptime").read_text().split()[0]), 1)
    except (OSError, IndexError, ValueError):
        pass
    try:
        payload["load_1m"], payload["load_5m"], payload["load_15m"] = (
            round(value, 2) for value in os.getloadavg()
        )
    except OSError:
        pass

    try:
        milli_celsius = int(Path("/sys/class/thermal/thermal_zone0/temp").read_text())
        payload["temperature_c"] = round(milli_celsius / 1000.0, 1)
    except (OSError, ValueError):
        vcgencmd = shutil.which("vcgencmd")
        if vcgencmd:
            match = re.search(r"([-+]?\d+(?:\.\d+)?)", _command_text([vcgencmd, "measure_temp"]) or "")
            if match:
                payload["temperature_c"] = float(match.group(1))

    vcgencmd = shutil.which("vcgencmd")
    if vcgencmd:
        throttled = _command_text([vcgencmd, "get_throttled"])
        match = re.search(r"0x([0-9a-fA-F]+)", throttled or "")
        if match:
            value = int(match.group(1), 16)
            payload["throttled_raw"] = f"0x{value:x}"
            payload["undervoltage_now"] = bool(value & 0x1)
            payload["throttled_now"] = bool(value & 0x4)
            payload["undervoltage_ever"] = bool(value & 0x10000)
            payload["throttled_ever"] = bool(value & 0x40000)
            if payload["undervoltage_now"] or payload["undervoltage_ever"]:
                payload["warnings"].append("Pi 曾經或目前有欠壓")
            if payload["throttled_now"] or payload["throttled_ever"]:
                payload["warnings"].append("Pi 曾經或目前有降頻")

    tailscale = _command_text(["/usr/bin/tailscale", "status", "--json"], timeout=1.5)
    if tailscale:
        try:
            value = json.loads(tailscale)
            payload["tailscale_backend"] = value.get("BackendState")
            payload["tailscale_ips"] = value.get("TailscaleIPs", [])
        except json.JSONDecodeError:
            payload["tailscale_backend"] = "invalid-status"
    else:
        payload["tailscale_backend"] = "unavailable"
        payload["warnings"].append("Tailscale 狀態無法讀取")

    ip_command = shutil.which("ip")
    ip_output = _command_text([ip_command, "-br", "addr"]) if ip_command else None
    if ip_output:
        for line in ip_output.splitlines():
            fields = line.split(maxsplit=2)
            if len(fields) >= 2:
                payload["interfaces"][fields[0]] = {
                    "state": fields[1],
                    "addresses": fields[2].split() if len(fields) == 3 else [],
                }
    return payload


def _read_imu_observer_status(
    path: Path = IMU_OBSERVER_STATUS_PATH,
    *,
    now_monotonic: float | None = None,
) -> dict[str, Any]:
    """Expose the separate IMU observer's latest read-only sample safely.

    Both Pi services run as chenliangyu; the observer owns I2C and atomically
    publishes a small mode-0600 status file. The API only reads it and never
    opens I2C or changes sensor configuration.
    """

    try:
        raw = path.read_bytes()
        if len(raw) > IMU_OBSERVER_STATUS_MAX_BYTES:
            raise ValueError("observer status exceeds size limit")
        source = json.loads(raw)
    except FileNotFoundError:
        return {"state": "unavailable", "fresh": False, "error": "status_file_missing"}
    except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
        return {
            "state": "unavailable",
            "fresh": False,
            "error": f"status_file_unreadable:{type(exc).__name__}",
        }

    if not isinstance(source, dict):
        return {"state": "unavailable", "fresh": False, "error": "status_payload_invalid"}

    try:
        status_monotonic = float(source["status_monotonic"])
    except (KeyError, TypeError, ValueError):
        return {"state": "unavailable", "fresh": False, "error": "status_timestamp_missing"}

    now = time.monotonic() if now_monotonic is None else now_monotonic
    status_age = max(0.0, now - status_monotonic)
    state = source.get("state") if isinstance(source.get("state"), str) else "unknown"
    fresh = state == "sampling_52hz" and status_age <= IMU_OBSERVER_STATUS_STALE_SECONDS
    rate = source.get("rate")
    stream_hz = rate.get("stream_hz") if isinstance(rate, dict) else None
    # The observer's delivery rate; anything outside its whitelist is dropped so consumers fall back to 52 Hz.
    stream_hz = stream_hz if type(stream_hz) is int and stream_hz in IMU_STREAM_HZ_CHOICES else None
    latest = source.get("latest")
    if not isinstance(latest, dict):
        latest = None
    raw_sample_age = source.get("sample_age_seconds")
    sample_age = (
        max(0.0, float(raw_sample_age))
        if isinstance(raw_sample_age, (int, float)) and math.isfinite(raw_sample_age)
        else None
    )
    return {
        "state": state,
        "fresh": fresh,
        "stream_hz": stream_hz,
        "imu_data_fresh": fresh and source.get("imu_data_fresh") is True,
        "gyro_data_fresh": fresh and source.get("gyro_data_fresh") is True,
        "accel_data_fresh": fresh and source.get("accel_data_fresh") is True,
        "status_age_seconds": round(status_age, 3),
        "sample_age_seconds": sample_age,
        "baseline_valid": source.get("baseline_valid") is True,
        "runtime_release": source.get("runtime_release")
        if isinstance(source.get("runtime_release"), dict)
        else None,
        "yaw_reference_confidence": source.get("yaw_reference_confidence"),
        "latest_classification": source.get("latest_classification"),
        "latest": latest,
        **({"error": source["error"]} if isinstance(source.get("error"), str) else {}),
    }
