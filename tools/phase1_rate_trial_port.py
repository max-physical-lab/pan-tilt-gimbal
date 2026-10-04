"""Adapter from Phase 1 study scheduling to one controlled rate trial."""

from __future__ import annotations

from gimbalctl.phase1_study_coordinator_contracts import RateTrialRequest
from gimbalctl.phase1_candidate_control import CandidateOwnerBinding
from gimbalctl.phase1_study_session_ports import RateTrialOperation
from gimbalctl.phase1_study_control import Phase1StudyControlPort
from phase1_rate_trial_operation import Phase1RateTrialOperation


class Phase1RateTrialPort:
    """Create trial handles while one service-level owner lease remains held."""

    def __init__(self, control: Phase1StudyControlPort, session_id: str,
                 binding: CandidateOwnerBinding) -> None:
        self.control = control
        self.session_id = session_id
        self.binding = binding

    def start_rate_trial(self, request: RateTrialRequest) -> RateTrialOperation:
        if not self.control.owner_is_current(self.binding.instance_id):
            raise RuntimeError("the pinned monolithic CAN owner is no longer current")
        return Phase1RateTrialOperation(
            self.control, self.session_id, self.binding.instance_id, request,
            self.binding.encoder_sources_by_axis,
        )
