from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

from gimbalctl.phase1.candidate.session import Phase1CandidateRequest
from tools.phase1_api import candidate_evidence as phase1_candidate_evidence
from tools.phase1_api.candidate_evidence import CandidateRingCursors, Phase1CandidateEvidence


class _Session:
    def __init__(self, **_kwargs):
        self.archive_directory = Path("/tmp/phase1-candidate-manifest-test")
        self.finished = None

    def start(self):
        pass

    def close_capture(self):
        return SimpleNamespace(complete=True, start_sequences={1: 0, 2: 0}, incomplete_reasons=())

    def finish(self, **kwargs):
        self.finished = kwargs
        outcome = (
            kwargs["session_outcome"]
            if kwargs["cleanup_confirmed"]
            else "cleanup_unconfirmed"
        )
        return SimpleNamespace(
            sealed=True,
            complete=outcome == "phase1_single_candidate_completed",
            reasons=(),
            manifest={"session_outcome": outcome},
        )


def _evidence(monkeypatch, tmp_path, metadata):
    monkeypatch.setattr(phase1_candidate_evidence, "Phase1StudyEvidenceSession", _Session)
    request = Phase1CandidateRequest(1, -12.5, 2.4, 200, True)
    evidence = Phase1CandidateEvidence(
        object(),
        request,
        session_id="candidate-metadata-test",
        archive_root=tmp_path,
        owner_instance_id="owner-test",
        encoder_source="poll",
        encoder_sources_by_axis={1: "poll", 2: "auto_return"},
        session_metadata=metadata,
    )
    return evidence


def test_success_manifest_receives_reproducible_candidate_metadata(monkeypatch, tmp_path):
    evidence = _evidence(
        monkeypatch,
        tmp_path,
        {
            "candidate_request": {
                "axis": 1,
                "target_degrees": -12.5,
                "t_ref_seconds": 2.4,
                "update_rate_hz": 200,
                "torque_release_canary_confirmed": True,
            },
            "signed_target_degrees": -12.5,
            "fresh_position_references": {"1": {"status": "ok", "counts": 1234}},
            "runtime_identity": {"component": "gimbal-control-runtime", "revision": "abc"},
            "motion_configuration_before_path": {"update_rate_hz": 200},
        },
    )
    evidence.cursors = CandidateRingCursors(0, 0, 0, 0, 0, 0, 0, 0, 0)
    evidence.assert_healthy = lambda: None
    evidence._build_and_append_window = lambda **_kwargs: SimpleNamespace(
        integrity_gaps=(),
        policy_evidence=SimpleNamespace(
            rate=SimpleNamespace(
                moving_f5_average_rate_hz=199.0,
                encoder_rate_hz=50.0,
                encoder_sample_age_p95_seconds=0.02,
                maximum_encoder_gap_seconds=0.03,
            ),
            motion=SimpleNamespace(verdict=SimpleNamespace(value="pass")),
        ),
    )

    result = evidence.build_and_archive(
        moving_start=1.0,
        moving_end=2.0,
        settle_start=2.1,
        settle_end=2.4,
        path_id="path-test",
        reference_generation=4,
        runtime_settled=True,
    )

    metadata = evidence.session.finished["session_metadata"]
    assert result["status"] == "complete"
    assert result["session_outcome"] == metadata["session_outcome"]
    assert metadata["candidate_request"]["target_degrees"] == -12.5
    assert metadata["fresh_position_references"]["1"]["counts"] == 1234
    assert metadata["runtime_identity"]["revision"] == "abc"
    assert metadata["path_id"] == "path-test"
    assert metadata["session_outcome"] == "phase1_single_candidate_completed"
    assert metadata["settle_window_end_monotonic_seconds"] == 2.4


def test_failed_manifest_keeps_request_and_cancel_recovery_classification(monkeypatch, tmp_path):
    evidence = _evidence(
        monkeypatch,
        tmp_path,
        {
            "candidate_request": {"target_degrees": -12.5, "t_ref_seconds": 2.4},
            "fresh_position_references": {"1": {"status": "ok", "counts": 1234}},
        },
    )

    result = evidence.fail_and_seal(
        "cancel cleanup unconfirmed",
        cleanup_confirmed=False,
        session_outcome="failed",
        cancel_requested=True,
    )

    metadata = evidence.session.finished["session_metadata"]
    assert result["session_outcome"] == "cleanup_unconfirmed"
    assert metadata["candidate_request"]["target_degrees"] == -12.5
    assert metadata["fresh_position_references"]["1"]["counts"] == 1234
    assert metadata["cancel_requested"] is True
    assert metadata["session_outcome"] == "cleanup_unconfirmed"
    assert metadata["recovery_required"] is True
    assert metadata["candidate_terminal_outcome"] == "recovery_required"
