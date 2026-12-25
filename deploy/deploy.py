#!/usr/bin/env python3
"""Ship one commit to the Raspberry Pi (Lyra) and switch every service to it.

    deploy.py push       ship HEAD, switch, read every service back; if one does not come up, put everything back
    deploy.py status     the commit each service runs and its health, against HEAD
    deploy.py rollback   back to the release before this one

A release is the tree of one commit in /opt/pan-tilt-gimbal/releases/<commit>; every unit runs from the symlink
/opt/pan-tilt-gimbal/current. This file is both halves: the local half sends the file itself and the tree over
ssh, and the class ``Pi`` does the work there as root. docs/gimbal-release.md tells how to use it.
"""

from __future__ import annotations

import argparse
import compileall
import fcntl
import glob
from http.client import HTTPException
import io
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tarfile
import time
from typing import Any
from urllib.request import urlopen

ADDRESS = "100.99.30.38"
SSH = ("ssh", "-T", "-oBatchMode=yes", "-oConnectTimeout=8", f"chenliangyu@{ADDRESS}")
SHIPPED = ("src", "tools", "web", "deploy")
NOT_SHIPPED = (":(exclude)tools/benchmark", ":(exclude)tools/diagnostics", ":(exclude)tools/gimbal_benchmark.py")
KEEP = 3

UNITS = "etc/systemd/system"
API = "pan-tilt-gimbal-api.service"
CAMERA = "pan-tilt-gimbal-camera.service"  # the operator's switch: started again only if it ran
API_STATUS = f"http://{ADDRESS}:8765/api/status"
# Started and read back in this order: the unit, the page it reports on (a URL or a file), where that page
# holds its identity, and the field that must hold this value for the service to be healthy.
SERVICES = (
    ("pan-tilt-gimbal-fan-api.service", f"http://{ADDRESS}:8766/api/fan/release", "release", "status", "ok"),
    (API, API_STATUS, "gimbal.runtime_release", "status", "ok"),
    ("pan-tilt-gimbal-imu-observer.service", "run/pan-tilt-gimbal-imu-observer/status.json", "runtime_release", "state", "sampling_52hz"),
    ("pan-tilt-gimbal-tft-display.service", "run/pan-tilt-gimbal-tft-display/status.json", "runtime_release", "display.state", "rendered"),
    ("pan-tilt-gimbal-panel.service", "http://127.0.0.1:8787/api/diagnostics/local-release", "release", "status", "ok"),
)
STARTED = (*(service[0] for service in SERVICES), "pan-tilt-gimbal-network-watchdog.timer", "pan-tilt-gimbal-tailscale-watchdog.timer")
# Host files beside the units, source in the release and target. The host reads them only when it boots.
BOOT_FILES = (
    ("deploy/config/pan-tilt-gimbal-journald.conf", "etc/systemd/journald.conf.d/50-pan-tilt-gimbal.conf"),
    ("deploy/config/pan-tilt-gimbal-st7789-config.txt", "boot/firmware/gimbal-st7789.txt"),
    ("deploy/config/gimbal-nidec-pwm-overlay.dts", "boot/firmware/overlays/gimbal-nidec-pwm.dtbo"),
    ("deploy/config/gimbal-fan-boot.txt", "boot/firmware/config.txt"),
)
# Files of earlier installations that would override or fight a unit of this one: they move into the backup.
# A unit this repository stops shipping goes in here too.
RETIRED_UNITS = (
    *(f"p900-{name}.service" for name in (
        "gpio-safe-off", "gimbal-api", "fan-api", "imu-observer", "tft-backlight", "tft-display", "network-watchdog", "tailscale-watchdog")),
    "p900-network-watchdog.timer", "p900-tailscale-watchdog.timer", "pan-tilt-gimbal-control.service",
)
RETIRED = (
    *RETIRED_UNITS, f"{API}.d/90-control-runtime-release.conf", f"{API}.d/90-control-facade.conf",
    "pan-tilt-gimbal-imu-observer.service.d/90-release.conf", "pan-tilt-gimbal-tft-display.service.d/95-release.conf",
)
ALL_UNITS = (*RETIRED_UNITS, *STARTED, CAMERA)


class Refused(Exception):
    """Nothing was changed."""


class Failed(Exception):
    """The switch was started and did not work."""


def say(text: str) -> None:
    try:
        print(text, flush=True)
    except OSError:
        pass  # the connection is gone; the switch still has to finish or be undone


def content(path: Path) -> bytes | None:
    return path.read_bytes() if path.is_file() else None


def dig(page: Any, path: str) -> Any:
    for key in path.split("."):
        page = page.get(key) if isinstance(page, dict) else None
    return page


class Pi:
    def __init__(self, root: Path, systemctl: str, wait: float) -> None:
        self.root, self.command, self.wait = root, systemctl, wait
        self.home = root / "opt/pan-tilt-gimbal"
        self.releases, self.backups, self.current = self.home / "releases", self.home / "backups", self.home / "current"

    def systemctl(self, *words: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run([self.command, *words], capture_output=True, text=True, check=False)

    def state(self, unit: str) -> str:
        return self.systemctl("is-active", unit).stdout.strip()

    def running(self) -> str | None:
        """The commit ``current`` points at; None on a host this tool has not switched yet."""
        return os.readlink(self.current).removeprefix("releases/") if self.current.is_symlink() else None

    def page(self, where: str) -> Any:
        if not where.startswith("http"):
            return json.loads((self.root / where).read_bytes())
        with urlopen(where, timeout=3) as reply:
            return json.load(reply)

    def look(self, unit: str, where: str, identity: str, field: str, healthy: str) -> tuple[str | None, str]:
        """The commit a service reports, and what is wrong with it ('' for nothing)."""
        try:
            page = self.page(where)
        except (OSError, HTTPException, ValueError) as error:
            return None, f"does not answer ({error}); the unit is {self.state(unit)}"
        commit, answering = dig(page, f"{identity}.commit"), str(dig(page, f"{identity}.process_id"))
        pid = self.systemctl("show", "--property=MainPID", "--value", unit).stdout.strip()
        if answering != pid:
            return commit, f"process {answering} answers, but the unit runs process {pid}"
        return commit, "" if dig(page, field) == healthy else f"{field} is {dig(page, field)}"

    def wrong(self, commit: str | None, units: tuple[str, ...] | list[str]) -> dict[str, str]:
        """What keeps each of ``units`` from being up on ``commit``. The installation before this tool names no commit."""
        found = {unit: f"is {self.state(unit)}" for unit in units if self.state(unit) != "active"}
        for service in SERVICES if commit else ():
            reported, problem = self.look(*service)
            if service[0] in units and (problem or reported != commit):
                found[service[0]] = problem or f"runs {reported}"
        return found

    def gate(self) -> None:
        """Refuse unless the running control API reports idle, unpowered motors. No API running: nothing to protect."""
        if self.state(API) != "active":
            return
        try:
            page = self.page(API_STATUS)
        except (OSError, HTTPException, ValueError) as error:
            raise Refused(f"{API} runs but does not answer ({error}); look why, then stop it by hand") from None
        age, power = dig(page, "gimbal.status_age_seconds"), dig(page, "gimbal.motor_power")
        leases, motion = (dig(page, f"gimbal.{name}.axes") or {} for name in ("safety", "motion_control"))
        idle = {
            "its status is old or not ok": dig(page, "status") == "ok" and isinstance(age, (int, float)) and 0 <= age < 3,
            "motor power is not off": dig(power, "enabled") is False and dig(power, "physical_level") == 0,
            "an axis has a speed lease": set(leases) == {"1", "2"} and all(dig(axis, "active") is False for axis in leases.values()),
            "an axis moves or holds a reference": set(motion) == {"1", "2"} and all(
                dig(axis, "state") == "speed" and dig(axis, "reference_captured") is not True for axis in motion.values()),
        }
        if not all(idle.values()):
            raise Refused("the control API does not report idle, unpowered motors: " + "; ".join(reason for reason, passed in idle.items() if not passed))

    def unpack(self, commit: str, tree: bytes) -> Path:
        release, fresh = self.releases / commit, self.releases / ".unpacking"
        if not release.is_dir():
            shutil.rmtree(fresh, ignore_errors=True)
            fresh.mkdir(parents=True)
            with tarfile.open(fileobj=io.BytesIO(tree)) as archive:
                archive.extractall(fresh, filter="data")
            (fresh / "COMMIT").write_text(commit + "\n", encoding="ascii")
            compileall.compile_dir(fresh, quiet=2)  # the services may not write here, and would compile on every start
            os.sync()
            fresh.rename(release)
        return release

    def wanted(self, release: Path) -> dict[str, bytes]:
        """The host files of a release, by target."""
        files = {f"{UNITS}/{unit.name}": unit.read_bytes() for unit in (release / "deploy/units").iterdir()}
        for source, target in BOOT_FILES:
            files[target] = (release / source).read_bytes()
            if source.endswith(".dts"):
                files[target] = subprocess.run(
                    ["dtc", "-q", "-@", "-I", "dts", "-O", "dtb", release / source], check=True, capture_output=True).stdout
            elif target.endswith("/config.txt"):  # shared with the rest of the host: only the lines from BEGIN to END are ours
                block, text = files[target].strip(), content(self.root / target) or b""
                first, *_, last = map(re.escape, block.splitlines())
                text, found = re.subn(first + b".*?" + last, lambda _: block, text, count=1, flags=re.DOTALL)
                files[target] = text if found else text.rstrip() + b"\n\n" + block + b"\n"
        return files

    def write(self, target: str, new: bytes | None) -> None:
        path = self.root / target
        if new is None:
            return path.unlink(missing_ok=True)
        path.parent.mkdir(parents=True, exist_ok=True)
        fresh = path.with_name(path.name + ".new")
        with fresh.open("wb") as out:
            out.write(new)
            out.flush()
            os.fsync(out.fileno())
        os.replace(fresh, path)

    def stop(self) -> None:
        self.systemctl("stop", *ALL_UNITS)  # a unit this host does not have is named on stderr and skipped
        still = [unit for unit in ALL_UNITS if self.state(unit) in ("active", "activating", "deactivating", "reloading")]
        if still:
            raise Failed(f"did not stop: {', '.join(still)}")

    def free_can(self, release: Path) -> None:
        channel = re.findall(r"--channel /(\S+)", (release / "deploy/units" / API).read_text(encoding="utf-8"))[0]
        device = os.path.realpath(self.root / channel)
        holders = {path.split("/")[-3] for path in glob.glob(f"{self.root}/proc/[0-9]*/fd/*") if os.path.realpath(path) == device}
        if holders:
            raise Failed(f"process {', '.join(sorted(holders))} still holds the CAN device")

    def install(self, commit: str | None, files: dict[str, bytes | None], start: tuple[str, ...] | list[str]) -> dict[str, str]:
        """With every unit stopped: write ``files`` (None removes one), point ``current`` at ``commit``, start.
        Returns what is still wrong after the wait, by unit."""
        for target, new in files.items():
            self.write(target, new)
        os.sync()  # /boot is FAT: a power cut soon after the rename has left config.txt empty before
        if commit is None:
            self.current.unlink(missing_ok=True)
        else:
            fresh = self.home / "current.new"
            fresh.unlink(missing_ok=True)
            fresh.symlink_to(f"releases/{commit}")
            os.replace(fresh, self.current)
        self.systemctl("daemon-reload")
        self.systemctl("reset-failed", *start)
        for unit in start:
            self.systemctl("start", unit)
        deadline = time.monotonic() + self.wait
        while (wrong := self.wrong(commit, start)) and time.monotonic() < deadline:
            time.sleep(0.5)
        return wrong

    def saved(self) -> list[tuple[Path, dict[str, Any]]]:
        """The backups, newest first. One exists exactly as long as its switch is in effect."""
        folders = sorted(self.backups.glob("[0-9]*"), reverse=True)
        return [(folder, json.loads((folder / "switch.json").read_bytes())) for folder in folders]

    def save(self, commit: str, targets: list[str]) -> Path:
        """Copy what the switch to ``commit`` will replace. Numbered, not dated: this host's clock can go back."""
        number = max((int(folder.name[:4]) for folder, _ in self.saved()), default=0) + 1
        backup, fresh = self.backups / f"{number:04d}-{commit[:12]}", self.backups / ".saving"
        shutil.rmtree(fresh, ignore_errors=True)
        fresh.mkdir(parents=True)
        for target in targets:
            if (old := content(self.root / target)) is not None:
                (fresh / "files" / target).parent.mkdir(parents=True, exist_ok=True)
                (fresh / "files" / target).write_bytes(old)
        active = [unit for unit in ALL_UNITS if self.state(unit) == "active"]
        record = {"from": self.running(), "to": commit, "files": targets, "active": active}
        (fresh / "switch.json").write_text(json.dumps(record, indent=1), encoding="utf-8")
        os.sync()
        return fresh.rename(backup)

    def restore(self, backup: Path) -> None:
        record = json.loads((backup / "switch.json").read_bytes())
        before = record["from"] or "the installation before this tool"
        say(f"putting back {before}")
        try:
            self.stop()
        except Failed as error:
            say(str(error))
        files = {target: content(backup / "files" / target) for target in record["files"]}
        wrong = self.install(record["from"], files, record["active"])
        if wrong:
            raise Failed(f"{before} is back, but not every service is up (its files stay in {backup}):\n{self.report(wrong)}")
        shutil.rmtree(backup)
        say(f"{before} is back and every service is up")

    def report(self, wrong: dict[str, str]) -> str:
        return "\n".join(f"{unit}: {problem}\n{self.systemctl('status', '--no-pager', '--full', '--lines=20', unit).stdout}" for unit, problem in wrong.items())

    def push(self, commit: str, tree: bytes) -> None:
        release = self.unpack(commit, tree)
        wanted, before = self.wanted(release), self.running()
        files: dict[str, bytes | None] = {target: new for target, new in wanted.items() if content(self.root / target) != new}
        files |= {f"{UNITS}/{name}": None for name in RETIRED if (self.root / UNITS / name).is_file()}
        if before == commit and not files and not self.wrong(commit, STARTED):
            return say(f"{commit} already runs and is healthy")
        self.gate()
        camera = (CAMERA,) if self.state(CAMERA) == "active" else ()
        backup = self.save(commit, list(files))
        say(f"switching from {before or 'the installation before this tool'} to {commit}; files: {', '.join(files) or 'none'}")
        try:
            self.stop()
            self.free_can(release)
            failure = self.report(self.install(commit, files, (*STARTED, *camera)))
        except Exception as error:  # whatever it is, the services are down and have to come back
            failure = f"{type(error).__name__}: {error}"
        if failure:
            say(f"FAILED {commit}\n{failure}")
            self.restore(backup)
            raise Failed(f"{commit} was not deployed")
        at_boot = [unit.name for unit in (release / "deploy/units").iterdir() if "[Install]" in unit.read_text(encoding="utf-8")]
        if (enabled := self.systemctl("enable", *at_boot)).returncode:
            raise Failed(f"every service runs {commit}, but they will not all start at boot: {enabled.stderr}")
        if before == commit:  # a repair: there is nothing to go back to
            shutil.rmtree(backup)
        self.prune(commit)
        say(f"every service runs {commit} and is healthy")
        if boot := [target for _, target in BOOT_FILES if target in files]:
            say(f"REBOOT NEEDED for {', '.join(boot)}")

    def rollback(self) -> None:
        running = self.running()
        backup = next((folder for folder, record in self.saved() if record["to"] == running), None)
        if backup is None:
            raise Refused("no earlier release is kept")
        self.gate()
        self.restore(backup)

    def prune(self, commit: str) -> None:
        """Keep this release and the ones before it, and the backup of the installation before this tool."""
        keep = [commit]
        for backup, record in self.saved():
            if record["from"] is None or record["from"] in keep:
                continue
            if len(keep) < KEEP:
                keep.append(record["from"])
            else:
                shutil.rmtree(backup)
        for release in self.releases.iterdir():
            if release.name not in keep:
                shutil.rmtree(release)

    def status(self, head: str) -> None:
        good = True
        for service in SERVICES:
            commit, problem = self.look(*service)
            good = good and commit == head and not problem
            say(f"{service[0]:38}{(commit or 'unknown')[:12]:14}{'HEAD' if commit == head else 'not HEAD':10}{problem or 'healthy'}")
        if not good:
            raise Failed(f"not every service runs {head[:12]} (HEAD) and is healthy")


def on_the_pi(args: argparse.Namespace) -> None:
    pi = Pi(args.root, args.systemctl, args.wait)
    if args.command == "status":
        return pi.status(args.commit)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)  # losing the connection must not stop a switch halfway
    os.umask(0o022)
    pi.home.mkdir(parents=True, exist_ok=True)
    lock = os.open(pi.home, os.O_RDONLY)
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise Refused("another deploy is running") from None
    if args.command == "rollback":
        return pi.rollback()
    tree = sys.stdin.buffer.read()
    if len(tree) != args.bytes:
        raise Refused(f"only {len(tree)} of {args.bytes} bytes of the release arrived")
    pi.push(args.commit, tree)


def send(args: argparse.Namespace) -> int:
    def git(*words: str, check: bool = True) -> subprocess.CompletedProcess[bytes]:
        return subprocess.run(["git", "-C", Path(__file__).resolve().parents[1], *words], check=check, stdout=subprocess.PIPE)

    commit, tree = git("rev-parse", "HEAD").stdout.decode().strip(), b""
    if args.command == "push":
        if changes := git("status", "--porcelain", "--", *SHIPPED).stdout.decode():
            raise Refused(f"these changes are not committed:\n{changes}")
        if git("merge-base", "--is-ancestor", commit, "origin/main", check=False).returncode:
            raise Refused(f"{commit} is not on origin/main")
        tree = git("archive", "--format=tar", commit, "--", *SHIPPED, *NOT_SHIPPED).stdout
    script = Path(__file__).read_bytes()
    start = f"import sys; exec(compile(sys.stdin.buffer.read({len(script)}), 'deploy.py', 'exec'))"
    there = ["sudo", "-n", "python3", "-c", start, args.command, f"--commit={commit}", f"--bytes={len(tree)}",
             f"--root={args.root}", f"--systemctl={args.systemctl}", f"--wait={args.wait}"]
    return subprocess.run([*SSH, shlex.join(there)], input=script + tree, check=False).returncode


def main() -> int:
    parser = argparse.ArgumentParser(prog="deploy.py", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=("push", "status", "rollback"))
    parser.add_argument("--root", type=Path, default=Path("/"), help="root directory of the target (tests)")
    parser.add_argument("--systemctl", default="systemctl", help="the systemctl to use there (tests)")
    parser.add_argument("--wait", type=float, default=60.0, help="seconds the services have to come up")
    parser.add_argument("--commit", help=argparse.SUPPRESS)  # given only by the local half: this is the half on the Pi
    parser.add_argument("--bytes", type=int, help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        if not args.commit:
            return send(args)
        on_the_pi(args)
        return 0
    except (Refused, Failed) as error:
        say(f"{type(error).__name__.lower()}: {error}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
