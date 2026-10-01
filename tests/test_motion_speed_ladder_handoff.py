from __future__ import annotations

import io
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1] / "src"))

from gimbalctl.motion_speed_ladder_runtime import MotionSpeedLadderRuntime  # noqa: E402


def test_group_start_waits_for_low_speed_reference_handoff_to_settle(tmp_path: Path) -> None:
    axes = {
        str(axis): {
            "state": "speed",
            "reference_captured": False,
            "position_range_degrees": {"minimum": -60.0, "maximum": 60.0},
            "trace_sequence": 0,
            "observed_speed_sequence": 0,
            "encoder_feedback_sequence": 0,
        }
        for axis in (1, 2)
    }
    snapshots = 0

    def capture_reference(_session_id: str, axis: int) -> dict:
        axes[str(axis)]["state"] = "stopping"
        axes[str(axis)]["reference_captured"] = True
        return {
            "status": "ok",
            "motion": {
                **axes[str(axis)],
                "reference_coordinate_counts": 1000 + axis,
                "measured_speed_rpm": -1,
                "tracking_speed_degrees_per_second": 1.5,
            },
        }

    def motion_snapshot() -> dict:
        nonlocal snapshots
        snapshots += 1
        if snapshots >= 3:
            for state in axes.values():
                state["state"] = "settled"
        return {"axes": {axis: dict(state) for axis, state in axes.items()}}

    runtime = MotionSpeedLadderRuntime(
        experiment_root=tmp_path,
        preflight=lambda: {"ready": True},
        monitor=lambda _session_id: {"ready": True},
        set_active=lambda _session_id: None,
        capture_reference=capture_reference,
        set_can_enabled=lambda _session_id, axis, enabled: {
            "status": "ok",
            "node_id": axis,
            "enabled": enabled,
            "stop_readback_rpm": 0 if not enabled else None,
        },
        set_velocity_caps=lambda _session_id, _caps: {"status": "ok"},
        set_update_rate=lambda _session_id, rate: {"status": "ok", "requested_update_rate_hz": rate},
        move_target=lambda *_args: {"status": "accepted"},
        move_waypoints=lambda *_args: {"status": "accepted"},
        stop_motion=lambda _session_id: {"status": "stopping"},
        emergency_stop=lambda _session_id: {"all_axes_stopped": True},
        release_references=lambda _session_id: {"released": True},
        motion_snapshot=motion_snapshot,
        command_trace=lambda *_args: {"samples": []},
        speed_trace=lambda *_args: {"samples": []},
        encoder_trace=lambda *_args: {"samples": []},
        imu_capture=lambda *_args: {"state": "complete"},
    )
    runtime._session_id = "test-session"
    runtime._events = io.StringIO()

    captured = runtime._restore_drive_torque_for_group("test-session", "update-rate-100hz")

    assert snapshots >= 3
    assert all(axes[str(axis)]["state"] == "settled" for axis in (1, 2))
    assert all(captured[axis]["state"] == "settled" for axis in (1, 2))
    events = [json.loads(row) for row in runtime._events.getvalue().splitlines()]
    ready = next(event for event in events if event["event"] == "group_references_ready")
    assert ready["details"]["initial_axes"]["1"]["measured_speed_rpm"] == -1
    restored = next(event for event in events if event["event"] == "holding_torque_restored_for_group")
    assert restored["details"]["confirmed"] is True
    assert all(state["state"] == "settled" for state in restored["details"]["settled_axes"].values())
