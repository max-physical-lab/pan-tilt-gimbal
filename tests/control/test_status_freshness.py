from __future__ import annotations

import pytest

from control_runtime.state_helpers import _status_refreshing_snapshot


@pytest.mark.parametrize(
    ("cached_refreshing", "age_seconds", "motion_active", "expected"),
    [
        (True, 0.1, False, True),
        (False, 0.81, False, True),
        (False, 0.1, True, True),
        (False, 0.1, False, False),
        (False, None, False, True),
    ],
)
def test_status_is_marked_refreshing_when_cached_axes_are_not_current(
    cached_refreshing: object,
    age_seconds: float | None,
    motion_active: bool,
    expected: bool,
) -> None:
    assert (
        _status_refreshing_snapshot(cached_refreshing, age_seconds, motion_active)
        is expected
    )
