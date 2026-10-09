from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import stat

from gimbalctl.encoder.stationary_preflight_evidence import record_preflight_failure


def _record(root: Path, *, session_id: str = "session-1", axes: dict | None = None):
    return record_preflight_failure(
        archive_root=root,
        session_id=session_id,
        reason="axis_1_must_be_disabled_and_stopped",
        raw_axes=axes or {"1": {"node_id": 1, "can_enabled": False, "speed_rpm": 13}},
        observation_started_monotonic_ns=1_000,
        observation_started_at_utc=datetime.now(timezone.utc).isoformat(),
        observation_finished_monotonic_ns=2_000,
    )


def test_failure_record_is_standalone_typed_and_content_addressed(tmp_path: Path) -> None:
    evidence = _record(tmp_path)
    assert evidence.evidence_path is not None
    assert evidence.evidence_error is None
    assert evidence.axes[0].failed_conditions == ("must_be_stopped", "auto_return_state_unknown")
    assert evidence.observation_finished_monotonic_ns >= evidence.observation_started_monotonic_ns

    path = Path(evidence.evidence_path)
    assert path.parent.name == "auto-return-preflight-failures"
    assert stat.S_IMODE(path.stat().st_mode) == 0o600
    envelope = json.loads(path.read_text(encoding="utf-8"))
    canonical = json.dumps(
        envelope["record"], sort_keys=True, separators=(",", ":"), ensure_ascii=False
    ).encode("utf-8")
    assert hashlib.sha256(canonical).hexdigest() == envelope["record_sha256"]
    assert envelope["record"]["raw_axes"] == {"1": {"node_id": 1, "can_enabled": False, "speed_rpm": 13}}


def test_failure_record_refuses_overwrite_and_retains_original_bytes(tmp_path: Path) -> None:
    first = _record(tmp_path)
    assert first.evidence_path is not None
    path = Path(first.evidence_path)
    original = path.read_bytes()

    second = _record(tmp_path, axes={"1": {"node_id": 1, "can_enabled": True, "speed_rpm": 0}})

    assert second.evidence_path is None
    assert second.evidence_error and "FileExistsError" in second.evidence_error
    assert path.read_bytes() == original


def test_bad_or_unknown_readbacks_are_reported_as_unknown(tmp_path: Path) -> None:
    evidence = _record(tmp_path, axes={"2": {"node_id": 2, "can_enabled": None, "speed_rpm": None}})
    assert evidence.axes[0].failed_conditions == (
        "enable_state_unknown",
        "speed_state_unknown",
        "auto_return_state_unknown",
    )
