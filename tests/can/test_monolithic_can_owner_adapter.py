from __future__ import annotations

from types import SimpleNamespace

import pytest

from gimbalctl.motion.runtime import PlannedMotionRuntime
from control_runtime.monolithic_can_owner_adapter import MonolithicCanOwnerAdapter


@pytest.fixture
def adapter() -> MonolithicCanOwnerAdapter:
    return MonolithicCanOwnerAdapter(
        SimpleNamespace(motion_runtime=PlannedMotionRuntime()), lease_mode="phase1_study"
    )


@pytest.mark.parametrize("name", ["f5_trace", "encoder_trace", "speed_trace"])
def test_trace_readers_use_runtime_default_limit_when_none_is_given(
    adapter: MonolithicCanOwnerAdapter, name: str
) -> None:
    snapshot = getattr(adapter, name)(1)
    assert snapshot["latest_sequence"] == 0


def test_feedback_cycles_use_runtime_default_limit_when_none_is_given(
    adapter: MonolithicCanOwnerAdapter,
) -> None:
    assert adapter.feedback_cycles(1)["latest_read_cycle_id"] == 0


def test_explicit_limit_is_still_forwarded_and_validated(adapter: MonolithicCanOwnerAdapter) -> None:
    with pytest.raises(ValueError, match="limit"):
        adapter.f5_trace(1, limit=4096)
