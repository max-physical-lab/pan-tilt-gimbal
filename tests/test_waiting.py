"""The shared waits, and that no test goes around them."""

from __future__ import annotations

import re
from pathlib import Path
from types import SimpleNamespace

import pytest
from waiting import wait_until

WALL_CLOCK_WAIT = re.compile(r"while [^\n]*(monotonic|perf_counter|time)\(\)")


def test_a_stop_of_the_whole_test_does_not_use_up_a_wait(monkeypatch: pytest.MonkeyPatch) -> None:
    """What the code under test does once both continue after a SIGSTOP must still be seen."""

    now = [0.0]

    def stopped_for_a_minute(_seconds: float) -> None:
        now[0] += 60.0

    monkeypatch.setattr("waiting.time", SimpleNamespace(monotonic=lambda: now[0], sleep=stopped_for_a_minute))
    assert wait_until(lambda: now[0] >= 180.0 and "seen", timeout=1.0) == "seen"


def test_a_wait_for_something_that_never_comes_fails() -> None:
    with pytest.raises(AssertionError, match="stayed false"):
        wait_until(lambda: False, timeout=0.01)


def test_no_test_waits_on_the_wall_clock() -> None:
    tests = Path(__file__).parent
    found = [
        f"{path.relative_to(tests)}:{number}"
        for path in sorted(tests.rglob("*.py"))
        for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1)
        if WALL_CLOCK_WAIT.search(line)
    ]
    assert not found, "use waiting.polls or waiting.wait_until"
