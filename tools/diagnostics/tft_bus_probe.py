#!/usr/bin/env python3
"""Measure what the TFT really puts on the SPI bus, from the kernel's own counters.

The renderer's status file only reports what user space asked the framebuffer to write. The
SPI controller's statistics (`/sys/bus/spi/devices/spi0.0/statistics`) count the bytes the
panel driver actually transferred, so this is the evidence for bus load, whole-frame refreshes
and the bytes the kernel sends per attitude update. Read-only; one ssh session to the Pi.

    tft_bus_probe.py [--seconds 10] [--host 100.99.30.38] [--json]
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys

DEFAULT_HOST = "100.99.30.38"
SSH_USER = "chenliangyu"
FRAME_BYTES = 240 * 320 * 2

REMOTE_SCRIPT = r"""
import json, os, subprocess, sys, time
seconds = float(sys.argv[1])
spi = "/sys/bus/spi/devices/spi0.0"
status_path = "/run/pan-tilt-gimbal-tft-display/status.json"

def pid():
    out = subprocess.run(["pgrep", "-f", "pan-tilt-gimbal-tft-display monitor"], capture_output=True, text=True).stdout.split()
    return int(out[0]) if out else None

def read(path):
    with open(path) as handle:
        return handle.read().strip()

def snap(process):
    display = json.load(open(status_path)).get("display", {})
    ticks = None
    if process is not None:
        fields = read(f"/proc/{process}/stat").rsplit(")", 1)[1].split()
        ticks = int(fields[11]) + int(fields[12])
    return {
        "t": time.monotonic(),
        "bytes": int(read(spi + "/statistics/bytes")),
        "transfers": int(read(spi + "/statistics/transfers")),
        "display": {key: display.get(key, 0) for key in (
            "render_count", "attitude_render_count", "control_render_count",
            "system_refresh_count", "full_frame_write_count")},
        "cpu_ticks": ticks,
    }

try:
    requested = int.from_bytes(open(spi + "/of_node/spi-max-frequency", "rb").read(4), "big")
except OSError:
    requested = None
try:
    core = int(subprocess.run(["vcgencmd", "measure_clock", "core"], capture_output=True, text=True).stdout.split("=")[1])
except (OSError, IndexError, ValueError):
    core = None
process = pid()
before = snap(process)
time.sleep(seconds)
after = snap(process)
print(json.dumps({"before": before, "after": after, "requested_hz": requested, "core_hz": core,
                  "clock_ticks_per_s": os.sysconf("SC_CLK_TCK")}))
"""


def actual_spi_hz(requested_hz: int | None, core_hz: int | None) -> float | None:
    """The BCM2835 SPI driver divides the core clock by the next even integer >= the ratio."""
    if not requested_hz or not core_hz:
        return None
    divisor = -(-core_hz // requested_hz)
    divisor += divisor % 2
    return core_hz / divisor


def summarize(raw: dict) -> dict:
    before, after = raw["before"], raw["after"]
    elapsed = after["t"] - before["t"]
    if elapsed <= 0:
        raise ValueError("probe window must have positive duration")
    delta = {key: after["display"][key] - before["display"][key] for key in before["display"]}
    spi_bytes = after["bytes"] - before["bytes"]
    clock = actual_spi_hz(raw.get("requested_hz"), raw.get("core_hz"))
    full_bytes = delta["full_frame_write_count"] * FRAME_BYTES
    attitude = delta["attitude_render_count"]
    cpu = None
    if before["cpu_ticks"] is not None and after["cpu_ticks"] is not None:
        cpu = 100.0 * (after["cpu_ticks"] - before["cpu_ticks"]) / raw["clock_ticks_per_s"] / elapsed
    return {
        "seconds": round(elapsed, 2),
        "spi_clock_hz": clock,
        "spi_bytes_per_s": round(spi_bytes / elapsed),
        "spi_transfers_per_s": round((after["transfers"] - before["transfers"]) / elapsed, 1),
        "bus_occupancy_percent": round(100.0 * spi_bytes * 8 / elapsed / clock, 1) if clock else None,
        "attitude_updates_per_s": round(attitude / elapsed, 2),
        "control_updates_per_s": round(delta["control_render_count"] / elapsed, 2),
        "full_frame_writes": delta["full_frame_write_count"],
        "full_frame_share_of_bus_bytes_percent": round(100.0 * full_bytes / spi_bytes, 1) if spi_bytes else 0.0,
        "bytes_per_attitude_update_excluding_full_frames": (
            round((spi_bytes - full_bytes) / attitude) if attitude else None
        ),
        "display_process_cpu_percent": round(cpu, 1) if cpu is not None else None,
    }


def probe(host: str, seconds: float) -> dict:
    result = subprocess.run(
        ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", f"{SSH_USER}@{host}",
         "python3", "-", str(seconds)],
        input=REMOTE_SCRIPT, capture_output=True, text=True, timeout=seconds + 30, check=False,
    )
    if result.returncode != 0:
        raise RuntimeError(f"probe failed on {host}: {result.stderr.strip() or result.returncode}")
    return json.loads(result.stdout)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    try:
        summary = summarize(probe(args.host, args.seconds))
    except (RuntimeError, ValueError, subprocess.SubprocessError, OSError) as error:
        print(error, file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps(summary, indent=2))
    else:
        for key, value in summary.items():
            print(f"{key:52} {value}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
