"""Motor power cut confirmation, event journal, and transport health tests."""

from __future__ import annotations

import re
from pathlib import Path
from types import SimpleNamespace

from control.control_safety_support import bare_state, speed_state_with_fake_bus
from control_runtime.control_event_journal import ControlEventJournal
from gimbal_control_api import ApiState


def test_manual_power_cut_requires_confirmation_and_only_then_changes_gpio() -> None:
    class ManualBus:
        def send_speed(self, node_id: int, **kwargs: object) -> None:
            return None

        def read_speed(self, node_id: int, *, timeout: float) -> object:
            return SimpleNamespace(rpm=0)

        def enable(self, node_id: int, *, enabled: bool, timeout: float) -> list[bool]:
            return [True]

    class FakePower:
        def __init__(self) -> None:
            self.enabled = True
            self.set_calls: list[bool] = []

        def read(self) -> SimpleNamespace:
            return SimpleNamespace(
                pin=17,
                physical_level=int(self.enabled),
                logical_on=self.enabled,
                raw=f"17: op -- pd | {'hi' if self.enabled else 'lo'}",
            )

        def set(self, enabled: bool) -> SimpleNamespace:
            self.set_calls.append(enabled)
            self.enabled = enabled
            return self.read()

    state = speed_state_with_fake_bus(ManualBus())
    power = FakePower()
    state.motor_power = power
    state._motor_power_service = state._build_motor_power_service()

    rejected = state.set_motor_power(False)
    assert rejected["status"] == "manual_confirmation_required"
    assert power.set_calls == []
    assert power.enabled is True

    changed = state.set_motor_power(False, manual_confirmation=True)
    assert changed["status"] == "ok"
    assert power.set_calls == [False]
    assert power.enabled is False


def test_event_history_survives_api_restart(tmp_path: Path) -> None:
    state = bare_state()
    journal_path = tmp_path / "events.jsonl"
    state._event_journal = ControlEventJournal(
        journal_path, history_limit=256, max_bytes=4 * 1024 * 1024
    )
    state.motor_power = type(
        "FakePower",
        (),
        {"read": lambda self: type("FakeGpio", (), {
            "pin": 17,
            "physical_level": 0,
            "logical_on": False,
            "raw": "17: op -- pd | lo",
        })()},
    )()
    event = state._record_event(
        "motor_power_off",
        source="api",
        reason="explicit_manual_power_cut",
        details={"command_sequence": 7},
        power_transition=True,
    )

    restored = object.__new__(ApiState)
    restored._event_journal = ControlEventJournal(
        journal_path, history_limit=256, max_bytes=4 * 1024 * 1024
    )
    restored._restore_last_power_transition()

    sequence, events = restored._event_journal.snapshot(256)
    assert sequence == event["sequence"]
    assert restored._last_power_transition["reason"] == event["reason"]
    assert events[-1]["details"]["command_sequence"] == 7


def test_observability_records_causal_event_and_power_state() -> None:
    state = bare_state()
    state.motor_power = type(
        "FakePower",
        (),
        {"read": lambda self: type("FakeGpio", (), {
            "pin": 17,
            "physical_level": 0,
            "logical_on": False,
            "raw": "17: op -- pd | lo",
        })()},
    )()

    event = state._record_event(
        "motor_power_off",
        source="api",
        reason="explicit_manual_power_cut",
        details={"node_id": 1},
        power_transition=True,
    )

    assert event["event"] == "motor_power_off"
    assert event["source"] == "api"
    assert event["reason"] == "explicit_manual_power_cut"
    assert event["gpio17"]["physical_level"] == 0
    assert state.observability_snapshot()["last_power_transition"]["sequence"] == event["sequence"]


def test_the_can_guide_names_the_event_journal_the_control_unit_writes() -> None:
    root = Path(__file__).parents[2]
    unit = (root / "deploy" / "units" / "pan-tilt-gimbal-control.service").read_text(encoding="utf-8")
    (journal,) = [line.split("=", 2)[2] for line in unit.splitlines() if line.startswith("Environment=GIMBAL_EVENT_JOURNAL=")]
    guide = (root / "docs" / "gimbal-can.md").read_text(encoding="utf-8")
    assert re.findall(r"/var/lib/[\w./-]+/gimbal-events\.jsonl", guide) == [journal]


def test_can_transport_health_recovers_after_a_valid_axis_reply() -> None:
    state = bare_state()
    offline = {
        "motor_power": {"enabled": True},
        "axes": [{"node_id": 1, "online": False, "collision": False}],
    }
    state._update_can_transport_health(offline)
    assert state._can_transport_payload()["state"] == "degraded"

    online = {
        "motor_power": {"enabled": True},
        "axes": [{"node_id": 1, "online": True, "collision": False}],
    }
    state._update_can_transport_health(online)
    payload = state._can_transport_payload()
    assert payload["state"] == "ready"
    assert payload["failure_streak"] == 0
    assert payload["f5_pacer"] == {"state": "inline"}


def test_can_transport_payload_adds_the_streams_poll_counters_to_the_pacers_status() -> None:
    state = bare_state()
    state._can_session.current_pacer = lambda: SimpleNamespace(status=lambda: {"state": "running", "polls_sent": 7})
    state._f5_stream = SimpleNamespace(poll_counts={"planned": 9, "skipped": 2, "errors": 0})
    assert state._can_transport_payload()["f5_pacer"] == {
        "state": "running",
        "polls_sent": 7,  # the child's count of queries it wrote ...
        "slot_polls": {"planned": 9, "skipped": 2, "errors": 0},  # ... and what the stream scheduled or could not reserve
    }
