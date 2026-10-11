"""Offline smoothness benchmark: reference trajectories, metrics and A/B statistics for the Pan/Tilt gimbal.

Nothing here talks to the gimbal. The hardware runner feeds recorded encoder samples into these functions,
so every metric can be developed and regression-tested without moving a motor.
"""
