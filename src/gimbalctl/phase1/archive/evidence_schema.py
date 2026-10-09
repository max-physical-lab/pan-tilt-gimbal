"""Versioned names shared by the Phase 1 evidence archive writer and reader."""

WINDOW_SCHEMA = "phase1.evidence-window-archive.v1"
WINDOW_RECORD_NAME = "phase1_evidence_window"
WINDOW_ROWS_RECORD_NAME = "phase1_evidence_window_rows"
ROW_FAMILIES = ("f5_rows", "encoder_0x35_rows", "settle_rows", "speed_rows")
DEFAULT_ROWS_PER_CHUNK = 128


def validate_window_id(window_id: object) -> None:
    if not isinstance(window_id, str) or not window_id or len(window_id) > 160:
        raise ValueError("window_id must be a non-empty string of at most 160 characters")
