"""IMU sensor stream acquisition via SSH and I/O management."""

from __future__ import annotations

import json
import math
import os
import select
import shlex
import subprocess
import time

from imu_motion.definitions import SAMPLE_GAP_LIMIT_SECONDS, Sample


def ssh(host: str, remote: str, timeout: float = 5.0) -> str:
    result = subprocess.run(
        ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4", host, remote],
        check=True,
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    return result.stdout.strip()


class ImuStream:
    def __init__(self, host: str) -> None:
        self.host = host
        setup = ssh(
            host,
            "sudo -n sh -c 'set -eu; "
            "who=$(i2cget -y 1 0x6b 0x0f); "
            "a=$(i2cget -y 1 0x6b 0x10); "
            "g=$(i2cget -y 1 0x6b 0x11); "
            "c=$(i2cget -y 1 0x6b 0x12); "
            "printf \"%s %s %s %s\\n\" \"$who\" \"$a\" \"$g\" \"$c\"; "
            "i2cset -y 1 0x6b 0x10 0x30; "
            "i2cset -y 1 0x6b 0x11 0x30; "
            "i2cset -y 1 0x6b 0x12 0x44; "
            "printf \"%s %s %s %s\\n\" "
            "$(i2cget -y 1 0x6b 0x0f) "
            "$(i2cget -y 1 0x6b 0x10) "
            "$(i2cget -y 1 0x6b 0x11) "
            "$(i2cget -y 1 0x6b 0x12)'",
        )
        rows = [line.split() for line in setup.splitlines()]
        if len(rows) != 2 or rows[0][0].lower() != "0x69" or rows[1] != ["0x69", "0x30", "0x30", "0x44"]:
            raise RuntimeError(f"unexpected IMU identity/register configuration: {setup!r}")
        self.original = {0x10: int(rows[0][1], 16), 0x11: int(rows[0][2], 16), 0x12: int(rows[0][3], 16)}
        try:
            time.sleep(0.15)
            remote_stream_code = r"""
import importlib.util, json, signal, sys, time
from pathlib import Path

path = "/usr/local/libexec/pan-tilt-gimbal-imu-observer.py"
spec = importlib.util.spec_from_file_location("gimbal_imu_observer_stream", path)
if spec is None or spec.loader is None:
    raise RuntimeError("cannot load the deployed IMU reader")
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)
device = module.I2CDevice()
sensor = module.LSM6DS3(device, Path("/run/pan-tilt-gimbal-imu-observer"))
running = True
def stop(_signum, _frame):
    global running
    running = False
signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
latest_accel = None
try:
    while running:
        sample = sensor.read_sample()
        if sample is not None:
            if sample.accel_g is not None:
                latest_accel = sample.accel_g
            if sample.gyro_dps is not None and latest_accel is not None:
                print(json.dumps({
                    "timestamp": sample.gyro_monotonic,
                    "gyro_dps": sample.gyro_dps,
                    "accel_g": latest_accel,
                }, separators=(",", ":")), flush=True)
        else:
            time.sleep(module.SAMPLE_POLL_SECONDS)
finally:
    device.close()
"""
            remote_stream = (
                "sudo -n timeout 60s /usr/bin/python3 -u -c "
                + shlex.quote(remote_stream_code)
            )
            self.process = subprocess.Popen(
                ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4", host, remote_stream],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                bufsize=0,
            )
            self.read_buffer = bytearray()
        except BaseException:
            restore = "; ".join(
                f"i2cset -y 1 0x6b 0x{reg:02x} 0x{value:02x}"
                for reg, value in self.original.items()
            )
            ssh(self.host, f"sudo -n sh -c 'set -eu; {restore}'")
            raise

    def read(self, timeout: float = SAMPLE_GAP_LIMIT_SECONDS) -> Sample:
        if self.process.stdout is None:
            raise RuntimeError("IMU stream has no output")
        fd = self.process.stdout.fileno()
        deadline = time.monotonic() + timeout
        while b"\n" not in self.read_buffer:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("IMU sample stream stalled; issuing motor stop")
            ready, _, _ = select.select([fd], [], [], remaining)
            if not ready:
                raise TimeoutError("IMU sample stream stalled; issuing motor stop")
            chunk = os.read(fd, 4096)
            if not chunk:
                raise RuntimeError(f"IMU SSH stream ended (exit={self.process.poll()})")
            self.read_buffer.extend(chunk)
        line, _, rest = self.read_buffer.partition(b"\n")
        self.read_buffer = bytearray(rest)
        record = json.loads(line)
        timestamp = float(record["timestamp"])
        gyro = tuple(float(value) for value in record["gyro_dps"])
        accel = tuple(float(value) for value in record["accel_g"])
        if len(gyro) != 3 or len(accel) != 3 or not math.isfinite(timestamp):
            raise ValueError(f"invalid IMU stream record: {record!r}")
        return Sample(timestamp, gyro, accel)

    def close(self) -> None:
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        restore = "; ".join(f"i2cset -y 1 0x6b 0x{reg:02x} 0x{value:02x}" for reg, value in self.original.items())
        ssh(self.host, f"sudo -n sh -c 'set -eu; {restore}'")
