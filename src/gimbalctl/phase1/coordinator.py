"""Thin top-level composition of Phase 1 rate and ``T_ref`` workflows."""

from __future__ import annotations

from gimbalctl.phase1.coordinator_contracts import (
    MotionCandidatePort,
    Phase1StudyPlan,
    Phase1StudyResult,
    RateQualificationPort,
    StudyOutcome,
    StudyStage,
)
from gimbalctl.phase1.rate.workflow import Phase1RateQualificationWorkflow
from gimbalctl.phase1.tref_search import Phase1TRefSearchWorkflow


class Phase1StudyCoordinator:
    """Sequence the independent qualification and candidate-search workflows."""

    def __init__(
        self,
        *,
        plan: Phase1StudyPlan,
        rate_port: RateQualificationPort,
        candidate_port: MotionCandidatePort | None = None,
    ) -> None:
        self.plan = plan
        self.rate_port = rate_port
        self.candidate_port = candidate_port
        if plan.stage is StudyStage.RATE_AND_T_REF_SEARCH and candidate_port is None:
            raise ValueError("rate-and-T_ref study requires a candidate operation port")
        if plan.stage is StudyStage.RATE_QUALIFICATION_ONLY and candidate_port is not None:
            raise ValueError("rate-only study must not receive a candidate operation port")

    def run(self) -> Phase1StudyResult:
        rate_run = Phase1RateQualificationWorkflow(plan=self.plan, port=self.rate_port).run()
        if rate_run.terminal_outcome is not None or rate_run.selected_update_rate_hz is None:
            return Phase1StudyResult(
                outcome=(rate_run.terminal_outcome or StudyOutcome.NO_QUALIFIED_UPDATE_RATE),
                planner_start_t_ref_seconds=rate_run.planner_start_t_ref_seconds,
                selected_update_rate_hz=rate_run.selected_update_rate_hz,
                rate_levels=rate_run.rate_levels,
                sample_floor_seconds=rate_run.sample_floor_seconds,
                candidate_attempts=(),
                reproducibility_attempts=(),
                best_reproducible_t_ref_seconds=None,
                reason=rate_run.reason,
            )

        if self.plan.stage is StudyStage.RATE_QUALIFICATION_ONLY:
            return Phase1StudyResult(
                outcome=StudyOutcome.RATE_QUALIFICATION_COMPLETED,
                planner_start_t_ref_seconds=rate_run.planner_start_t_ref_seconds,
                selected_update_rate_hz=rate_run.selected_update_rate_hz,
                rate_levels=rate_run.rate_levels,
                sample_floor_seconds=rate_run.sample_floor_seconds,
                candidate_attempts=(),
                reproducibility_attempts=(),
                best_reproducible_t_ref_seconds=None,
            )

        assert self.candidate_port is not None
        search_run = Phase1TRefSearchWorkflow(
            plan=self.plan,
            rate_run=rate_run,
            port=self.candidate_port,
        ).run()
        return Phase1StudyResult(
            outcome=search_run.outcome,
            planner_start_t_ref_seconds=rate_run.planner_start_t_ref_seconds,
            selected_update_rate_hz=rate_run.selected_update_rate_hz,
            rate_levels=rate_run.rate_levels,
            sample_floor_seconds=rate_run.sample_floor_seconds,
            candidate_attempts=search_run.candidate_attempts,
            reproducibility_attempts=search_run.reproducibility_attempts,
            best_reproducible_t_ref_seconds=search_run.best_reproducible_t_ref_seconds,
            reason=search_run.reason,
        )
