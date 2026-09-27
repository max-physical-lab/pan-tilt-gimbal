#!/usr/bin/env python3
"""Fail closed if another known Pan-Tilt CAN control owner is running."""

from __future__ import annotations

import argparse
from pathlib import Path
import stat
import subprocess
import sys


# pan-tilt-gimbal-api.service is intentionally the new facade and can be in
# systemd's activating state while it pulls this core in via Requires=. Detect
# its old CAN-owning implementation by executable/process/device, not unit name.
LEGACY_UNITS = ("p900-gimbal-api.service",)


def _unit_is_active(unit: str) -> bool:
    result = subprocess.run(
        ["/usr/bin/systemctl", "is-active", "--quiet", unit],
        check=False,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    if result.returncode == 0:
        return True
    if result.returncode in {3, 4}:
        return False
    raise RuntimeError(f"cannot determine systemd state for {unit} (exit {result.returncode})")


def _legacy_processes(proc_root: Path) -> list[str]:
    owners: list[str] = []
    for process_dir in proc_root.iterdir():
        if not process_dir.name.isdecimal():
            continue
        try:
            raw = (process_dir / "cmdline").read_bytes()
        except (FileNotFoundError, ProcessLookupError):
            continue
        except PermissionError as error:
            raise RuntimeError(f"cannot inspect process {process_dir.name}; refusing CAN-owner startup") from error
        if not raw:
            continue
        arguments = [part.decode("utf-8", errors="replace") for part in raw.split(b"\0") if part]
        if any(Path(argument.split("=", 1)[-1]).name == "gimbal_control_api.py" for argument in arguments):
            owners.append(f"pid={process_dir.name} cmd={' '.join(arguments)[:300]}")
    return owners


def _device_openers(channel: Path, proc_root: Path) -> list[str]:
    device = channel.stat()
    if not stat.S_ISCHR(device.st_mode):
        raise RuntimeError(f"configured CAN channel is not a character device: {channel}")
    owners: list[str] = []
    for process_dir in proc_root.iterdir():
        if not process_dir.name.isdecimal():
            continue
        fd_dir = process_dir / "fd"
        try:
            descriptors = fd_dir.iterdir()
            for descriptor in descriptors:
                try:
                    opened = descriptor.stat()
                except (FileNotFoundError, ProcessLookupError):
                    continue
                except PermissionError as error:
                    raise RuntimeError(
                        f"cannot inspect file descriptors for process {process_dir.name}; refusing CAN-owner startup"
                    ) from error
                if stat.S_ISCHR(opened.st_mode) and opened.st_rdev == device.st_rdev:
                    try:
                        arguments = (process_dir / "cmdline").read_bytes().replace(b"\0", b" ")
                    except (FileNotFoundError, ProcessLookupError):
                        arguments = b"<process-exited>"
                    owners.append(
                        f"pid={process_dir.name} cmd={arguments.decode('utf-8', errors='replace')[:300]}"
                    )
                    break
        except (FileNotFoundError, ProcessLookupError):
            continue
        except PermissionError as error:
            raise RuntimeError(
                f"cannot inspect file descriptors for process {process_dir.name}; refusing CAN-owner startup"
            ) from error
    return owners


def check_control_owner(
    *,
    channel: Path,
    proc_root: Path = Path("/proc"),
    unit_is_active=_unit_is_active,
) -> None:
    active = [unit for unit in LEGACY_UNITS if unit_is_active(unit)]
    processes = _legacy_processes(proc_root)
    device_owners = _device_openers(channel, proc_root)
    if active or processes or device_owners:
        evidence = "; ".join([*(f"active unit={unit}" for unit in active), *processes, *device_owners])
        raise RuntimeError("another CAN control owner is still active: " + evidence)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channel", type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        check_control_owner(channel=args.channel)
    except (OSError, RuntimeError) as error:
        print(f"CAN control owner startup refused: {error}", file=sys.stderr)
        return 1
    print("CAN control owner preflight passed: no legacy owner is active", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
