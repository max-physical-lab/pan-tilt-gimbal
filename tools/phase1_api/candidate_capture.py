"""Compatibility names for the shared bounded motion-trace capture."""

from control_runtime.motion_trace_capture import MotionTraceCapture, MotionTraceCursors

CandidateRingCapture = MotionTraceCapture
CandidateRingCursors = MotionTraceCursors

__all__ = ["CandidateRingCapture", "CandidateRingCursors"]
