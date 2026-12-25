"""The control service as a real process, driven over HTTP, against two simulated drives on a pseudo terminal.

Only outside behaviour counts here: what the service answers, and what the drives heard and did.
"""

from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import sys
import time
import uuid
from collections.abc import Iterator
from pathlib import Path
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

import pytest

from tests.e2e.drives import COUNTS_PER_TURN, START_COUNTS, Drives, Heard
from tests.waiting import LONGER_THAN_A_STOP, polls, wait_until

HERE = Path(__file__).parent
SERVICE = HERE.parents[1] / "tools" / "gimbal_control_api.py"
PAN, TILT = AXES = 1, 2
MOTOR_TURNS_PER_AXIS_TURN = {PAN: 6, TILT: 4}
UPDATE_RATE_HZ = 200
LEASE_SECONDS = 1.5


class Refused(Exception):
    """The service answered with an HTTP error."""

    def __init__(self, status: int, body: dict[str, Any]) -> None:
        super().__init__(f"HTTP {status}: {body}")
        self.status, self.body = status, body


class Machine:
    """The bench: drives, their supply switch, and the service that is started against them."""

    def __init__(self, folder: Path) -> None:
        self._folder = folder
        power = folder / "motor-power"
        power.write_text("0\n")
        self.drives = Drives(power)
        self.jobs = folder / "jobs.jsonl"
        self.process: subprocess.Popen[bytes] | None = None
        self._environment = {name: value for name, value in os.environ.items() if not name.startswith("GIMBAL_")} | {
            "PATH": f"{HERE / 'bin'}:{os.environ['PATH']}",
            "BENCH_POWER_FILE": str(power),
            "GIMBAL_EVENT_JOURNAL": str(folder / "events.jsonl"),
        }

    def start(self) -> None:
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        self._url = f"http://127.0.0.1:{port}"
        self.process = subprocess.Popen(  # its log goes where pytest shows it when the test fails
            [sys.executable, str(SERVICE), "--port", str(port), "--channel", self.drives.channel],
            env=self._environment, cwd=self._folder,
        )
        wait_until(self._answers, timeout=20.0)
        self.owner = self.status()["control_owner_instance_id"]

    def _answers(self) -> bool:
        assert self.process.poll() is None, "the service ended while it was starting"
        try:
            return bool(self.get("/api/status"))
        except URLError:
            return False

    def close(self) -> None:
        if self.process and self.process.poll() is None:
            self.process.kill()
            self.process.wait()
        self.drives.close()

    def get(self, path: str) -> dict[str, Any]:
        with urlopen(self._url + path, timeout=LONGER_THAN_A_STOP) as response:
            return json.load(response)

    def status(self) -> dict[str, Any]:
        return self.get("/api/status")["gimbal"]

    def key(self, *, age_seconds: float = 0.0) -> str:
        return f"{self.owner}.{_base36(round((time.time() - age_seconds) * 1000))}.{uuid.uuid4().hex}"

    def post(self, path: str, key: str | None = None, **body: Any) -> dict[str, Any]:
        request = Request(self._url + path, json.dumps(body).encode(), {"Content-Type": "application/json", "Idempotency-Key": key or self.key()})
        try:
            with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
                return json.load(response)
        except HTTPError as error:
            with error:
                raise Refused(error.code, json.load(error)) from None

    def when_settled(self, path: str, **body: Any) -> dict[str, Any]:
        """Send a command that is refused until the service has seen both axes stand still, as the benchmark does."""

        def send() -> dict[str, Any] | None:
            try:
                return self.post(path, **body)
            except Refused as refused:
                if refused.status != 409:
                    raise
                return None

        return wait_until(send, timeout=10.0)

    def power_on(self) -> None:
        self.start()
        self.post("/api/power/motor", enabled=True)
        for node in AXES:
            self.post("/api/motor/enable", node_id=node, enabled=True)

    def start_path(self, pan: float, tilt: float, *, t_ref_seconds: float, **options: Any) -> dict[str, Any]:
        """Reference both axes where they stand and start a path from there."""

        for node in AXES:
            self.when_settled("/api/motion/position/reference", node_id=node)
        return self.when_settled(
            "/api/motion/position/path", action="start", waypoints=[{"pan_degrees": pan, "tilt_degrees": tilt}],
            t_ref_seconds=t_ref_seconds, update_rate_hz=UPDATE_RATE_HZ, wait_seconds=60, **options,
        )["path"]

    def told(self, path: dict[str, Any]) -> dict[str, Any]:
        """What became of a path, by its record, as soon as that no longer calls it running."""

        def ended() -> dict[str, Any] | None:
            record = self.get(f"/api/jobs/{path['path_id']}")
            return record if record["status"] != "running" else None

        return wait_until(ended, timeout=15.0)

    def claim(self, node: int, *, replaces: str | None = None) -> str:
        return self.post("/api/motor/speed/claim", node_id=node, replaces=replaces, wait_seconds=60)["operator_claim"]

    def speed(self, node: int, rad_s: float, claim: str | None, *, key: str | None = None) -> dict[str, Any]:
        operator = {"operator_claim": claim} if claim else {}
        return self.post("/api/motor/speed", key, node_id=node, angular_velocity_rad_s=rad_s, wait_seconds=60, **operator)

    def degrees(self, node: int) -> float:
        """How far the axis has turned since the bench was built, on the output side."""

        turns = (self.drives.now(node).counts - START_COUNTS) / COUNTS_PER_TURN
        return turns * 360 / MOTOR_TURNS_PER_AXIS_TURN[node]

    def events(self, *names: str) -> list[str]:
        """The names of the journal's events so far, of those asked for."""

        lines = (self._folder / "events.jsonl").read_text().splitlines()
        return [name for name in (json.loads(line)["event"] for line in lines) if name in names]

    def sent_to_move(self, node: int, *, since: float = 0.0) -> list[Heard]:
        return [frame for frame in self.drives.heard if frame.node == node and frame.moves and frame.at >= since]

    def holds_still(self, *, seconds: float) -> None:
        """Both drives stand, enabled and powered, and nothing asks them to move."""

        since, stands = time.monotonic(), {node: self.degrees(node) for node in AXES}
        for _ in polls(seconds):
            pass
        for node in AXES:
            drive = self.drives.now(node)
            assert (drive.rpm, drive.enabled, drive.powered) == (0, True, True)
            assert self.degrees(node) == stands[node]
            assert self.sent_to_move(node, since=since) == []


def _base36(value: int) -> str:
    digits = ""
    while value:
        value, rest = divmod(value, 36)
        digits = "0123456789abcdefghijklmnopqrstuvwxyz"[rest] + digits
    return digits


@pytest.fixture
def machine(tmp_path: Path) -> Iterator[Machine]:
    machine = Machine(tmp_path)
    try:
        yield machine
    finally:
        machine.close()
    assert machine.drives.rejected == []


def test_a_path_reaches_its_target_on_evenly_spaced_commands(machine: Machine) -> None:
    machine.power_on()
    path = machine.start_path(60.0, -30.0, t_ref_seconds=3.0)

    record = machine.told(path)
    assert (record["outcome"], record["stopped"], record["target"]) == ("done", False, [{"pan": 60.0, "tilt": -30.0}])
    assert record["by"] == {"role": "operator_panel", "client": "127.0.0.1"}
    asked, end = record["evidence"]
    assert set(asked) == {"job", "boot", "kind", "t", "by", "target", "digest", "event"}
    assert end["pose"] == {"pan": pytest.approx(60.0, abs=0.05), "tilt": pytest.approx(-30.0, abs=0.05)}
    assert end["run_t"] > 0.9 * path["duration_seconds"] and "why" not in end
    machine.holds_still(seconds=0.5)
    assert machine.degrees(PAN) == pytest.approx(60.0, abs=0.05)
    assert machine.degrees(TILT) == pytest.approx(-30.0, abs=0.05)
    for node in AXES:
        times = [frame.at for frame in machine.sent_to_move(node)]
        gaps = sorted(later - earlier for earlier, later in zip(times, times[1:]))
        assert sum(gaps) == pytest.approx(path["duration_seconds"], rel=0.2)  # the slow ends move less than a count at a time
        assert len(gaps) == pytest.approx(sum(gaps) * UPDATE_RATE_HZ, rel=0.05)
        assert gaps[len(gaps) // 2] == pytest.approx(1 / UPDATE_RATE_HZ, rel=0.2)


def test_stop_ends_a_path_where_the_axes_are_and_keeps_holding_them(machine: Machine) -> None:
    machine.power_on()
    path = machine.start_path(180.0, -90.0, t_ref_seconds=6.0)
    wait_until(lambda: machine.degrees(PAN) > 5, timeout=10.0)

    for node in AXES:  # as the page's stop button does
        machine.post("/api/motor/stop", node_id=node)

    record = machine.told(path)
    end = record["evidence"][-1]
    assert (record["outcome"], record["stopped"], end["why"], end["ended_by"]) == (
        "short", True, "stop_requested", {"role": "operator_panel"},
    )
    machine.holds_still(seconds=1.0)
    assert 5 < machine.degrees(PAN) < 90
    assert end["pose"]["pan"] == pytest.approx(machine.degrees(PAN), abs=0.05)


def _power_goes_off(machine: Machine) -> None:
    machine.post("/api/power/motor", enabled=False, manual_confirmation=True)


def _service_dies(machine: Machine) -> None:
    machine.process.kill()
    machine.process.wait()
    machine.start()


@pytest.mark.parametrize(("happens", "status", "last"), [
    (_power_goes_off, "ended", {"outcome": "stale", "stopped": False, "why": "motor_power_off"}),
    (_service_dies, "unknown", {"event": "intent"}),
])
def test_a_path_that_lost_its_power_or_its_service_is_not_told_as_done(
    machine: Machine, happens: Any, status: str, last: dict[str, Any]
) -> None:
    machine.power_on()
    path = machine.start_path(60.0, -30.0, t_ref_seconds=3.0)
    wait_until(lambda: machine.degrees(PAN) > 5, timeout=10.0)

    happens(machine)

    record = machine.told(path)
    assert record["status"] == status and last.items() <= record["evidence"][-1].items()


def test_a_path_taken_over_names_its_successor_and_each_has_its_own_end(machine: Machine) -> None:
    machine.power_on()
    first = machine.start_path(60.0, -30.0, t_ref_seconds=3.0)
    wait_until(lambda: machine.degrees(PAN) > 5, timeout=10.0)
    second = machine.post(
        "/api/motion/position/path", action="retarget_latest", replaces=first["path_id"], waypoints=[{"pan_degrees": 10.0, "tilt_degrees": 5.0}], wait_seconds=60,
    )

    taken, arrived = machine.told(first), machine.told(second["path"])
    assert (arrived["outcome"], arrived["target"]) == ("done", [{"pan": 10.0, "tilt": 5.0}])
    assert (taken["outcome"], taken["stopped"], taken["target"]) == ("stale", False, [{"pan": 60.0, "tilt": -30.0}])
    end = taken["evidence"][-1]
    assert (end["why"], end["ended_by"], end["replaced_by"]) == ("superseded_by_new_path", arrived["by"], second["job"])
    listed = machine.get("/api/jobs?n=2")
    assert [record["job"] for record in listed["jobs"]] == [second["job"], first["path_id"]]
    with pytest.raises(HTTPError, match="404"):
        machine.get("/api/jobs/never-given")


def test_a_path_that_cannot_be_recorded_does_not_start(machine: Machine) -> None:
    machine.jobs.mkdir()
    machine.power_on()
    for node in AXES:
        machine.when_settled("/api/motion/position/reference", node_id=node)
    with pytest.raises(Refused, match="job_journal_unsaved") as refused:
        machine.post(
            "/api/motion/position/path", action="start", waypoints=[{"pan_degrees": 60.0, "tilt_degrees": -30.0}],
            t_ref_seconds=3.0, update_rate_hz=UPDATE_RATE_HZ, wait_seconds=60,
        )
    assert machine.get(f"/api/jobs/{refused.value.body['job']}")["status"] == "not_sent"
    assert [frame for node in AXES for frame in machine.sent_to_move(node)] == []


def test_a_release_is_refused_while_a_path_moves_the_axis(machine: Machine) -> None:
    machine.power_on()
    path = machine.start_path(60.0, -30.0, t_ref_seconds=3.0)
    with pytest.raises(Refused, match="409"):
        machine.post("/api/motion/position/release", node_id=PAN)
    machine.told(path)
    machine.when_settled("/api/motion/position/release", node_id=PAN)

    rows = [row for row in machine.get("/api/events")["events"] if "release" in row["event"]]
    assert [(row["event"], row["details"]["path_id"]) for row in sorted(rows, key=lambda row: row["sequence"])] == [
        ("planned_position_release_refused", path["path_id"]),
        ("planned_position_reference_released", path["path_id"]),
    ]


def test_a_speed_lasts_as_long_as_its_heartbeats(machine: Machine) -> None:
    machine.power_on()
    lease = machine.speed(PAN, 1.0, machine.claim(PAN))["lease_generation"]
    for _ in range(9):  # 2.7 s, well past one lease
        for _ in polls(0.3):
            pass
        last_beat = time.monotonic()
        machine.post("/api/motor/speed/heartbeat", node_id=PAN, angular_velocity_rad_s=1.0, lease_generation=lease)
    assert machine.drives.now(PAN).rpm == 57  # 1 rad/s at the axis, behind the 6:1 gear

    wait_until(lambda: machine.drives.now(PAN).rpm == 0, timeout=5.0)
    stop = next(frame for frame in machine.drives.heard if frame.at > last_beat and frame.data[0] == 0xF6)
    assert stop.at - last_beat < LEASE_SECONDS + 0.5
    machine.holds_still(seconds=0.5)
    assert machine.events("motion_safety_stop_confirmed", "motion_safety_stop_unconfirmed") == ["motion_safety_stop_confirmed"]


def test_a_command_sent_twice_acts_once_and_a_late_one_never(machine: Machine) -> None:
    machine.power_on()
    claim, key = machine.claim(PAN), machine.key()

    assert machine.speed(PAN, 1.0, claim, key=key) == machine.speed(PAN, 1.0, claim, key=key)
    with pytest.raises(Refused, match="expired_mutation_key"):
        machine.speed(PAN, 2.0, claim, key=machine.key(age_seconds=1000))

    assert len(machine.sent_to_move(PAN)) == 1


def test_only_the_operator_who_holds_the_axis_commands_its_speed(machine: Machine) -> None:
    machine.power_on()
    first = machine.claim(PAN)
    machine.speed(PAN, 1.0, first)

    with pytest.raises(Refused, match="not_axis_operator"):
        machine.speed(PAN, -1.0, None)
    machine.claim(PAN, replaces=first)
    with pytest.raises(Refused, match="not_axis_operator"):
        machine.speed(PAN, -1.0, first)

    assert len(machine.sent_to_move(PAN)) == 1


@pytest.mark.parametrize(("asked_by", "noticed_within"), [({"encoder_poll_hz": 100}, 1.0), ({}, 1.5)], ids=["grid", "timer"])
def test_a_drive_that_falls_silent_ends_the_path_for_both_axes(machine: Machine, asked_by: dict[str, int], noticed_within: float) -> None:
    machine.power_on()
    path = machine.start_path(180.0, 90.0, t_ref_seconds=6.0, **asked_by)
    wait_until(lambda: machine.degrees(PAN) > 5, timeout=10.0)

    machine.drives.axes[TILT].silent, silent_at = True, time.monotonic()

    record = machine.told(path)
    assert (record["outcome"], record["stopped"]) == ("stale", False)
    assert record["evidence"][-1]["why"].startswith("can_position_update_failed: ")
    wait_until(lambda: machine.drives.now(PAN).rpm == 0)
    machine.holds_still(seconds=0.5)
    for node in AXES:
        assert machine.sent_to_move(node)[-1].at - silent_at < noticed_within  # the path had four more seconds to go
    assert [axis["online"] for axis in machine.status()["axes"]] == [True, False]


@pytest.mark.parametrize("motion", ["path", "speed"])
def test_stopping_the_service_stops_the_motors(machine: Machine, motion: str) -> None:
    machine.power_on()
    if motion == "path":
        path = machine.start_path(180.0, 90.0, t_ref_seconds=6.0)
    else:
        for node in AXES:
            machine.speed(node, 1.0, machine.claim(node))
    wait_until(lambda: all(abs(machine.degrees(node)) > 5 for node in AXES), timeout=10.0)

    machine.process.send_signal(signal.SIGTERM)

    wait_until(lambda: machine.process.poll() is not None, timeout=20.0)  # far inside the 90 s systemd allows
    assert machine.process.returncode == 0
    wait_until(lambda: all(machine.drives.now(node).rpm == 0 for node in AXES))
    machine.holds_still(seconds=0.2)
    assert abs(machine.degrees(PAN)) < 90  # the path was cut short, not waited for
    if motion == "path":
        machine.start()
        record = machine.told(path)
        assert (record["outcome"], record["stopped"], record["evidence"][-1]["ended_by"]) == ("short", True, {"role": "service_shutdown"})


def test_a_service_started_after_a_crash_stops_the_motors_it_finds_turning(machine: Machine) -> None:
    machine.power_on()
    for node in AXES:
        machine.speed(node, 1.0, machine.claim(node))
    machine.process.kill()
    machine.process.wait()
    wait_until(lambda: machine.drives.now(PAN).rpm == 57 and machine.drives.now(TILT).rpm == 38)

    restarted = time.monotonic()
    machine.start()

    for node in AXES:
        wait_until(lambda: machine.drives.now(node).rpm == 0)
        heard = [frame for frame in machine.drives.heard if frame.at > restarted and frame.node == node]
        stopped = next(frame.at for frame in heard if frame.data[0] == 0xF6)
        released = next(frame.at for frame in heard if frame.data[:2] == b"\xf3\x00")
        assert released - stopped > 38 * 192 * 50e-6  # the drive's own ramp: it brakes as long as it has torque
        assert machine.sent_to_move(node, since=restarted) == []
        assert machine.drives.now(node).powered
