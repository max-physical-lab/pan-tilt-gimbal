"""Waits for another thread or process, shared by all tests."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable, Iterator

POLL_SECONDS = 0.002
LONGER_THAN_A_STOP = 600.0  # for a library call that can only be given a wall-clock timeout: it just ends a hang


def polls(timeout: float) -> Iterator[None]:
    """Pace a wait and end it after ``timeout`` seconds of polling, counted in polls instead of wall-clock time.

    The job queue SIGSTOPs a whole test for up to minutes when its machine runs short of memory. A wall-clock deadline
    passes meanwhile, and the wait would end before the code under test could act again.
    """

    for _ in range(round(timeout / POLL_SECONDS)):
        yield
        time.sleep(POLL_SECONDS)


def wait_until[T](condition: Callable[[], T], timeout: float = 2.0) -> T:
    """Return what ``condition`` gives as soon as that is true; fail the test when it stays false."""

    for _ in polls(timeout):
        if result := condition():
            return result
    raise AssertionError(f"the condition stayed false for {timeout} s of polling")


def join(thread: threading.Thread, timeout: float = 10.0) -> None:
    """Join a thread that has to end; fail the test when it does not."""

    wait_until(lambda: not thread.is_alive(), timeout)
