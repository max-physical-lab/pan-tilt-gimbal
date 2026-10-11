#!/usr/bin/env python3
"""Show or change the gimbal's I2C sensor sampling rates, and record raw IMU captures.

The INA3221 power monitor is configured through the fan API (reachable over the tailnet). The
IMU observer's control endpoint is loopback-only on the Pi, so its calls go through ssh + curl.
Each service validates a request against the real I2C bus clock and refuses what it cannot carry,
so a rejected change is reported here with the service's own reason and nothing is half applied.

    sensor_rate.py show
    sensor_rate.py set imu [--odr 1660] [--stream-hz 52] [--batch-ms 5]
    sensor_rate.py set power --hz 800
    sensor_rate.py preset max|default
    sensor_rate.py raw-capture --seconds 10 [--out DIR]
"""

from __future__ import annotations

import argparse
import json
import shlex
import subprocess
import sys
import time
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

DEFAULT_HOST = "100.99.30.38"
SSH_USER = "chenliangyu"
FAN_API_PORT = 8766
IMU_CONTROL = "http://127.0.0.1:8767"
RAW_DIRECTORY = "/var/lib/pan-tilt-gimbal-imu-observer/raw"
# Presets send the whole IMU triple so the result never depends on what was stored before; an
# observer that predates stream_hz gets the same body without that key.
PRESETS = {
    "max": ({"odr_hz": 1660, "stream_hz": 52, "batch_ms": 5}, {"read_hz": 800}),
    "default": ({"odr_hz": 52, "stream_hz": 52, "batch_ms": 5}, {"read_hz": 2}),
}


class CliError(RuntimeError):
    pass


def _ssh(host: str, command: str, *, timeout: float = 30.0) -> str:
    result = subprocess.run(
        ["ssh", "-o", "BatchMode=yes", f"{SSH_USER}@{host}", command],
        capture_output=True, text=True, timeout=timeout, check=False,
    )
    if result.returncode:
        raise CliError(f"ssh failed ({result.returncode}): {result.stderr.strip() or result.stdout.strip()}")
    return result.stdout


def imu_call(host: str, path: str, body: object | None = None) -> dict:
    command = f"curl -sS -m 10 -w '\\n%{{http_code}}' {IMU_CONTROL}{path}"
    if body is not None:
        command += f" -H 'Content-Type: application/json' -d {shlex.quote(json.dumps(body))}"
    output = _ssh(host, command).rstrip("\n")
    text, _, code = output.rpartition("\n")
    document = json.loads(text) if text else {}
    if code != "200":
        raise CliError(f"IMU observer refused ({code}): {document.get('message', text)}")
    return document


def power_call(host: str, path: str, body: object | None = None) -> dict:
    data = None if body is None else json.dumps(body).encode()
    request = Request(f"http://{host}:{FAN_API_PORT}/api/power-monitor/{path}", data=data,
                      method="GET" if data is None else "POST",
                      headers={"Content-Type": "application/json"})
    try:
        with urlopen(request, timeout=10) as response:
            return json.loads(response.read())
    except HTTPError as exc:
        message = json.loads(exc.read() or b"{}").get("message", exc.reason)
        raise CliError(f"power monitor refused ({exc.code}): {message}") from None
    except URLError as exc:
        raise CliError(f"fan API unreachable: {exc.reason}") from None


def imu_body_for(host: str, body: dict) -> dict:
    """Drop `stream_hz` when the observer does not advertise it (an older release would answer 400)."""
    if "stream_hz" in body and "supported_stream_hz" not in imu_call(host, "/settings"):
        return {key: value for key, value in body.items() if key != "stream_hz"}
    return body


def show(host: str) -> dict:
    imu = imu_call(host, "/settings")
    power = power_call(host, "settings")["settings"]
    status = power_call(host, "status")["power"]
    return {"imu": imu, "power": power, "power_sampling": status.get("sampling"),
            "imu_raw_capture": imu_call(host, "/raw-capture")}


def raw_capture(host: str, seconds: float, out: Path) -> list[Path]:
    started = imu_call(host, "/raw-capture", {"seconds": seconds})
    deadline = time.monotonic() + seconds + 10
    state = started
    while time.monotonic() < deadline:
        time.sleep(0.5)
        state = imu_call(host, "/raw-capture")
        if state["state"] in ("complete", "error"):
            break
    if state["state"] != "complete":
        raise CliError(f"raw capture did not complete: {state}")
    out.mkdir(parents=True, exist_ok=True)
    fetched = []
    for suffix in (".bin", ".json"):
        remote = Path(state["path"]).with_suffix(suffix)
        if str(remote.parent) != RAW_DIRECTORY:
            raise CliError(f"unexpected raw capture location {remote}")
        local = out / remote.name
        local.write_bytes(subprocess.run(
            ["ssh", "-o", "BatchMode=yes", f"{SSH_USER}@{host}", f"cat {shlex.quote(str(remote))}"],
            capture_output=True, check=True, timeout=120,
        ).stdout)
        fetched.append(local)
    return fetched


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default=DEFAULT_HOST)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("show")
    setter = commands.add_parser("set")
    targets = setter.add_subparsers(dest="target", required=True)
    imu = targets.add_parser("imu")
    imu.add_argument("--odr", type=int, help="IMU sensor output data rate in Hz")
    imu.add_argument("--stream-hz", type=int, help="IMU delivery rate to SSE, analysis and the web charts")
    imu.add_argument("--batch-ms", type=int, help="FIFO drain period in milliseconds")
    power = targets.add_parser("power")
    power.add_argument("--hz", type=int, required=True, help="INA3221 read rate in Hz")
    preset = commands.add_parser("preset")
    preset.add_argument("name", choices=sorted(PRESETS))
    capture = commands.add_parser("raw-capture")
    capture.add_argument("--seconds", type=float, default=10.0)
    capture.add_argument("--out", type=Path, default=Path("imu-raw"))
    args = parser.parse_args(argv)
    try:
        if args.command == "show":
            result: object = show(args.host)
        elif args.command == "set" and args.target == "imu":
            body = {key: value for key, value in (
                ("odr_hz", args.odr), ("stream_hz", args.stream_hz), ("batch_ms", args.batch_ms),
            ) if value is not None}
            if not body:
                parser.error("set imu needs at least one of --odr, --stream-hz, --batch-ms")
            result = imu_call(args.host, "/settings", body)
        elif args.command == "set":
            result = power_call(args.host, "settings", {"read_hz": args.hz})["settings"]
        elif args.command == "preset":
            imu_body, power_body = PRESETS[args.name]
            result = {"imu": imu_call(args.host, "/settings", imu_body_for(args.host, imu_body)),
                      "power": power_call(args.host, "settings", power_body)["settings"]}
        else:
            result = [str(path) for path in raw_capture(args.host, args.seconds, args.out)]
    except (CliError, subprocess.SubprocessError, json.JSONDecodeError, KeyError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
