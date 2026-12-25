"""deploy/deploy.py from end to end: a real repository, the real remote half, a directory as the Pi's root.

``ssh`` and ``sudo`` run their command here, ``systemctl`` is a script that keeps each unit's state in a file, and
the services' pages come from a proxy (``http_proxy``) that answers from those files.
"""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import runpy
import shutil
import subprocess
import sys
import threading

import pytest

from waiting import LONGER_THAN_A_STOP

ROOT = Path(__file__).parents[2]
UNITS = "etc/systemd/system"
API, FAN, IMU, TFT, PANEL = (f"pan-tilt-gimbal-{name}.service" for name in ("api", "fan-api", "imu-observer", "tft-display", "panel"))
DROP_IN = f"{UNITS}/{API}.d/90-control-runtime-release.conf"
OLD_CONFIG = b"arm_64bit=1\n# BEGIN Pan-Tilt Gimbal fan-control overlays\nold\n# END Pan-Tilt Gimbal fan-control overlays\n[all]\nlast=1\n"

SYSTEMCTL = """
import json, os, sys
from pathlib import Path
pi, (verb, *words) = Path(os.environ["PI"]), sys.argv[1:]
units, state = [word for word in words if not word.startswith("-")], lambda unit: pi / "state" / unit
with (pi / "log").open("a") as log: log.write(" ".join([verb, *units]) + "\\n")
for unit in units:
    running = json.loads(state(unit).read_text()) if state(unit).exists() else {}
    if verb == "is-active": print("active" if running else "inactive")
    elif verb == "show": print(running.get("process_id", 0))
    elif verb == "status": print("last log line of", unit)
    elif verb == "stop": state(unit).unlink(missing_ok=True)
    elif verb == "start":
        overridden = list((pi / "etc/systemd/system" / f"{unit}.d").glob("*.conf"))
        current = pi / "opt/pan-tilt-gimbal/current"
        commit = None if overridden or not current.exists() else (current / "COMMIT").read_text().strip()
        broken = commit and (current / "tools/broken").exists() and unit in (current / "tools/broken").read_text()
        running = {"process_id": os.getpid(), "commit": "?" if broken else commit}
        state(unit).write_text(json.dumps(running))
        for name, page in {"imu-observer": {"state": "sampling_52hz"}, "tft-display": {"display": {"state": "rendered"}}}.items():
            if name in unit:
                (pi / f"run/pan-tilt-gimbal-{name}").mkdir(parents=True, exist_ok=True)
                (pi / f"run/pan-tilt-gimbal-{name}/status.json").write_text(json.dumps(page | {"runtime_release": running}))
"""


class Bench:
    def __init__(self, tmp_path: Path) -> None:
        self.pi, self.repo, self.power, self.http_proxy = tmp_path / "pi", tmp_path / "repo", False, ""
        for folder in ("state", UNITS, f"{UNITS}/{API}.d", "boot/firmware"):
            (self.pi / folder).mkdir(parents=True)
        (self.pi / "boot/firmware/config.txt").write_bytes(OLD_CONFIG)
        fakes = tmp_path / "fakes"
        fakes.mkdir()
        for name, text in {"ssh": 'for last; do :; done; exec sh -c "$last"', "sudo": 'shift; exec "$@"', "dtc": "echo compiled",
                           "python3": f'exec "{sys.executable}" "$@"', "systemctl": f'exec "{sys.executable}" "{tmp_path}/systemctl.py" "$@"'}.items():
            (fakes / name).write_text(f"#!/bin/sh\n{text}\n")
            (fakes / name).chmod(0o755)
        (tmp_path / "systemctl.py").write_text(SYSTEMCTL)
        self.env = os.environ | {"PI": str(self.pi), "PATH": f"{fakes}:{os.environ['PATH']}"}
        shutil.copytree(ROOT / "deploy", self.repo / "deploy", ignore=shutil.ignore_patterns("__pycache__"))
        for folder in ("src", "tools", "web"):
            (self.repo / folder).mkdir()
            (self.repo / folder / "file").write_text("1")
        self.git("init", "-q", "-b", "main")
        self.commit("tools/file", "first")

    def git(self, *words: str) -> str:
        who = ("-c", "user.name=t", "-c", "user.email=t@example.com", "-c", "commit.gpgsign=false")
        return subprocess.run(["git", *who, *words], cwd=self.repo, check=True, capture_output=True, text=True).stdout.strip()

    def commit(self, path: str, text: str, *, merged: bool = True) -> str:
        (self.repo / path).write_text(text)
        self.git("add", "-A")
        self.git("commit", "-q", "-m", text)
        if merged:
            self.git("update-ref", "refs/remotes/origin/main", "HEAD")
        return self.git("rev-parse", "HEAD")

    def deploy(self, command: str) -> subprocess.CompletedProcess[str]:
        (self.pi / "log").write_text("")
        return subprocess.run(
            [sys.executable, self.repo / "deploy/deploy.py", command, "--root", self.pi, "--systemctl", "systemctl", "--wait", "1"],
            env=self.env | {"http_proxy": self.http_proxy, "no_proxy": ""}, capture_output=True, text=True, check=False, timeout=LONGER_THAN_A_STOP)

    def runs(self) -> dict[str, str | None]:
        return {file.name: json.loads(file.read_text())["commit"] for file in (self.pi / "state").iterdir()}

    def host(self) -> dict[str, str]:
        """Every installed file and what ``current`` is; not what the tool keeps for itself."""
        files = {str(path): path.read_text() for top in ("etc", "boot") for path in (self.pi / top).rglob("*") if path.is_file()}
        current = self.pi / "opt/pan-tilt-gimbal/current"
        return files | {"current": os.readlink(current) if current.is_symlink() else "none"}

    def old_installation(self) -> None:
        for name in (API, FAN, IMU, TFT, PANEL, "p900-network-watchdog.timer"):
            (self.pi / UNITS / name).write_text("old unit")
            (self.pi / "state" / name).write_text(json.dumps({"process_id": 1, "commit": None}))
        (self.pi / DROP_IN).write_text("[Service]\nExecStart=old")

    def answer(self, url: str) -> dict:
        unit = {"8766": FAN, "8765": API, "8787": PANEL}[url.split(":")[2][:4]]
        identity = json.loads((self.pi / "state" / unit).read_text())
        gimbal = {"runtime_release": identity, "status_age_seconds": 0.1, "motor_power": {"enabled": self.power, "physical_level": int(self.power)},
                  "safety": {"axes": {"1": {"active": False}, "2": {"active": False}}},
                  "motion_control": {"axes": {"1": {"state": "speed"}, "2": {"state": "speed"}}}}
        return {"status": "ok", "release": identity, "gimbal": gimbal}


@pytest.fixture
def bench(tmp_path):
    bench = Bench(tmp_path)

    class Proxy(BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            body = json.dumps(bench.answer(self.path)).encode()
            self.send_response(200)
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args: object) -> None:
            return

    server = ThreadingHTTPServer(("127.0.0.1", 0), Proxy)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    bench.http_proxy = f"http://127.0.0.1:{server.server_port}"
    yield bench
    server.shutdown()
    server.server_close()


def test_the_first_push_takes_over_the_old_installation_and_rollback_gives_it_back(bench) -> None:
    bench.old_installation()
    before, commit = bench.host(), bench.git("rev-parse", "HEAD")
    pushed = bench.deploy("push")
    assert pushed.returncode == 0, pushed.stdout + pushed.stderr
    timers = {f"pan-tilt-gimbal-{name}-watchdog.timer" for name in ("network", "tailscale")}
    assert bench.runs() == dict.fromkeys({API, FAN, IMU, TFT, PANEL} | timers, commit)
    assert not (bench.pi / DROP_IN).exists() and not (bench.pi / UNITS / "p900-network-watchdog.timer").exists()
    config = (bench.pi / "boot/firmware/config.txt").read_text()
    assert config.startswith("arm_64bit=1\n# BEGIN") and "gpio=19=op,dl" in config and "old" not in config and config.endswith("overlays\n[all]\nlast=1\n")
    assert "REBOOT NEEDED" in pushed.stdout and "enable" in (bench.pi / "log").read_text()
    assert bench.deploy("status").returncode == 0

    assert bench.deploy("rollback").returncode == 0
    assert bench.host() == before and set(bench.runs()) == {API, FAN, IMU, TFT, PANEL, "p900-network-watchdog.timer"}
    assert bench.deploy("rollback").returncode == 1


@pytest.mark.parametrize("fault", ["a service does not come up", "the CAN device stays held"])
@pytest.mark.parametrize("first", [True, False])
def test_a_push_that_fails_puts_everything_back(bench, first: bool, fault: str) -> None:
    bench.old_installation()
    if not first:
        assert bench.deploy("push").returncode == 0
    before, ran = bench.host(), bench.runs()
    if fault == "the CAN device stays held":
        channel = bench.pi / (bench.repo / "deploy/units" / API).read_text().split("--channel /")[1].split()[0]
        for link, target in ((channel, bench.pi / "dev/ttyACM0"), (bench.pi / "proc/77/fd/5", channel)):
            link.parent.mkdir(parents=True)
            link.symlink_to(target)
    bench.commit("tools/broken", IMU if fault == "a service does not come up" else "none")
    (bench.repo / "deploy/units" / PANEL).write_text("[Service]\nExecStart=new")
    bench.commit("tools/file", "2")
    pushed = bench.deploy("push")
    assert pushed.returncode == 1
    assert (f"{IMU}: runs ?" in pushed.stdout and f"last log line of {IMU}" in pushed.stdout) if "service" in fault else "process 77 still holds" in pushed.stdout
    assert bench.host() == before and bench.runs() == ran


def test_a_push_is_refused_while_the_motors_have_power(bench) -> None:
    bench.old_installation()
    before, bench.power = bench.host(), True
    pushed = bench.deploy("push")
    assert pushed.returncode == 1 and "motor power is not off" in pushed.stdout
    assert bench.host() == before and "stop" not in (bench.pi / "log").read_text()


def test_pushing_the_running_commit_again_restarts_nothing_and_repairs_a_changed_file(bench) -> None:
    assert bench.deploy("push").returncode == 0  # nothing runs yet: a first installation
    again = bench.deploy("push")
    assert again.returncode == 0 and "already runs" in again.stdout and "stop" not in (bench.pi / "log").read_text()
    after = bench.host()
    (bench.pi / UNITS / PANEL).write_text("edited by hand")
    assert bench.deploy("push").returncode == 0 and bench.host() == after
    assert len(list((bench.pi / "opt/pan-tilt-gimbal/backups").iterdir())) == 1  # a repair is nothing to go back to
    (bench.pi / "state" / IMU).write_text(json.dumps({"process_id": 1}))  # restarted since; its page is the old process's
    status = bench.deploy("status")
    assert status.returncode == 1 and "but the unit runs process 1" in status.stdout


def test_three_releases_are_kept_and_rollback_walks_back_through_them(bench) -> None:
    commits = []
    for number in range(5):
        commits.append(bench.commit("web/file", f"page {number}"))
        assert bench.deploy("push").returncode == 0
    assert {folder.name for folder in (bench.pi / "opt/pan-tilt-gimbal/releases").iterdir()} == set(commits[-3:])
    for commit in reversed(commits[-3:-1]):
        assert bench.deploy("rollback").returncode == 0 and set(bench.runs().values()) == {commit}
    assert "no earlier release" in bench.deploy("rollback").stdout and set(bench.runs().values()) == {commits[-3]}


def test_only_a_clean_commit_on_origin_main_is_shipped(bench) -> None:
    bench.commit("tools/file", "not merged", merged=False)
    assert "is not on origin/main" in bench.deploy("push").stdout
    (bench.repo / "tools/file").write_text("edited")
    assert "not committed" in bench.deploy("push").stdout
    assert not (bench.pi / "opt").exists()


def test_every_unit_starts_from_the_shipped_files_and_the_standard_library_alone(tmp_path) -> None:
    tool = runpy.run_path(str(ROOT / "deploy/deploy.py"))
    shipped = subprocess.run(["git", "ls-files", "--", *tool["SHIPPED"], *tool["NOT_SHIPPED"]], cwd=ROOT, check=True, capture_output=True, text=True).stdout
    for name in shipped.splitlines():
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT / name, tmp_path / name)
    units = "".join(unit.read_text() for unit in (tmp_path / "deploy/units").iterdir())
    started = {tmp_path / name for name in re.findall(r"/opt/pan-tilt-gimbal/current/(\S+)", units)}
    assert {file.name for file in started if not file.is_file()} == set() and len(started) >= 10
    load = "import runpy, sys; sys.path.insert(0, sys.argv[1]); runpy.run_path(sys.argv[2], run_name='loaded')"
    for file in started:
        if file.suffix == ".py":
            loaded = subprocess.run([sys.executable, "-I", "-S", "-c", load, file.parent, file], capture_output=True, text=True, check=False)
            assert loaded.returncode == 0, loaded.stderr
