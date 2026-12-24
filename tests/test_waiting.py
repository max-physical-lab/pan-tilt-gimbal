"""The shared waits, and that no test goes around them."""

from __future__ import annotations

import ast
import re
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest
from waiting import join, wait_until

LIBRARY_WAITS = {"wait", "join", "result", "get", "communicate", "urlopen", "HTTPConnection", "run", "open"}
PAUSE_SECONDS = 0.3  # a bare wait this short only gives something time to happen; the test does not need it to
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


def test_joining_a_thread_that_does_not_end_fails() -> None:
    release = threading.Event()
    thread = threading.Thread(target=release.wait, daemon=True)
    thread.start()
    with pytest.raises(AssertionError, match="stayed false"):
        join(thread, timeout=0.01)
    release.set()
    join(thread)


def _short_library_waits(source: str) -> list[int]:
    """Lines where a library call may give up after a few seconds of wall-clock time on something the test needs."""

    tree = ast.parse(source)
    expects_nothing = {
        id(node.test.operand) for node in ast.walk(tree)
        if isinstance(node, ast.Assert) and isinstance(node.test, ast.UnaryOp) and isinstance(node.test.op, ast.Not)
    }
    bare = {id(node.value) for node in ast.walk(tree) if isinstance(node, ast.Expr)}
    found = []
    for call in ast.walk(tree):
        if not isinstance(call, ast.Call) or id(call) in expects_nothing:
            continue
        name = call.func.attr if isinstance(call.func, ast.Attribute) else getattr(call.func, "id", None)
        if name not in LIBRARY_WAITS:
            continue
        timeouts = [keyword.value for keyword in call.keywords if keyword.arg in {"timeout", "timeout_seconds"}]
        if name in {"wait", "join", "result"}:
            timeouts += call.args[:1]
        for timeout in timeouts:
            if isinstance(timeout, ast.Constant) and isinstance(timeout.value, (int, float)):
                if not (id(call) in bare and timeout.value <= PAUSE_SECONDS):
                    found.append(call.lineno)
    return found


@pytest.mark.parametrize(
    ("line", "short"),
    [
        ("assert done.wait(timeout=1)", True), ("done.wait(1)", True), ("assert done.wait(0.1)", True), ("thread.join(timeout=2)", True),
        ("urlopen(url, timeout=2)", True), ("app.wait(timeout_seconds=10)", True), ("assert not done.wait(0.05)", False),
        ("if not done.wait(5): raise TimeoutError", True),
        ("thread.join(timeout=0.05)", False), ("thread.join()", False), ("urlopen(url, timeout=LONGER_THAN_A_STOP)", False),
        ("', '.join(names)", False), ("row.get(1)", False),
    ],
)
def test_a_short_library_wait_is_recognised(line: str, short: bool) -> None:
    assert bool(_short_library_waits(line)) is short


def test_no_test_needs_a_library_call_to_return_within_a_few_seconds_of_wall_clock() -> None:
    tests = Path(__file__).parent
    found = [
        f"{path.relative_to(tests)}:{line}"
        for path in sorted(tests.rglob("*.py"))
        for line in _short_library_waits(path.read_text(encoding="utf-8"))
    ]
    assert not found, "use waiting.wait_until or waiting.join, or waiting.LONGER_THAN_A_STOP where only a timeout can be given"
