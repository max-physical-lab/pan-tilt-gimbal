"""Pin the planner's per-axis limits so runtime tests do not depend on the permissive production defaults."""

import os

for _axis in ("PAN", "TILT"):
    os.environ.setdefault(f"GIMBAL_{_axis}_MAX_VELOCITY_DPS", "15.0")
    os.environ.setdefault(f"GIMBAL_{_axis}_MAX_ACCELERATION_DPS2", "20.0")
    os.environ.setdefault(f"GIMBAL_{_axis}_MAX_JERK_DPS3", "80.0")
