from __future__ import annotations

import ast
from pathlib import Path

from gimbalctl import motion
from gimbalctl.axis_planner import JerkLimitedAxisPlanner
from gimbalctl.coordinated_planner import CoordinatedWaypointPlanner
from gimbalctl.motion_types import (
    AxisLimits,
    MotionIntent,
    MotionMode,
    MotionReference,
)


ROOT = Path(__file__).parents[1]
MIGRATED_CALLERS = (
    "src/gimbalctl/motion_runtime.py",
    "src/gimbalctl/motion_duration_study_runtime.py",
    "src/gimbalctl/coordinated_retarget.py",
    "src/gimbalctl/axis_position_state.py",
    "src/gimbalctl/coordinated_path_planning.py",
    "src/gimbalctl/position_controller.py",
    "src/gimbalctl/operator_motion_path.py",
)


def test_migrated_domain_callers_do_not_import_compatibility_shim() -> None:
    for relative_path in MIGRATED_CALLERS:
        path = ROOT / relative_path
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=relative_path)
        imports = [
            node
            for node in ast.walk(tree)
            if isinstance(node, ast.ImportFrom)
            and node.module == "motion"
            and node.level == 1
        ]
        assert not imports, f"{relative_path} imports through motion.py compatibility shim"


def test_motion_compatibility_exports_keep_domain_symbol_identity() -> None:
    assert motion.AxisLimits is AxisLimits
    assert motion.JerkLimitedAxisPlanner is JerkLimitedAxisPlanner
    assert motion.CoordinatedWaypointPlanner is CoordinatedWaypointPlanner
    assert motion.MotionIntent is MotionIntent
    assert motion.MotionMode is MotionMode
    assert motion.MotionReference is MotionReference
