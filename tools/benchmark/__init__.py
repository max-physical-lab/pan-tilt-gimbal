"""Gimbal motion benchmark: random points joined into one continuous path, flown with a single parameter (T_ref).

The run records the encoders, the commanded trajectory, the IMU and the motor power as time series and writes them to
one JSON file. Nothing here scales motion except T_ref: there are no speed, acceleration or jerk settings.
"""
