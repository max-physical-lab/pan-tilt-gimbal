"""Read-only telemetry helpers shared by the panel and TFT renderer.

Keep the history store lazy so a lightweight transport import does not also
load the panel's larger in-memory history implementation.
"""

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .history import TelemetryHistory

__all__ = ["TelemetryHistory"]


def __getattr__(name: str):
    if name == "TelemetryHistory":
        from .history import TelemetryHistory

        return TelemetryHistory
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
