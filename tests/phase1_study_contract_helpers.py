from __future__ import annotations

from gimbalctl.phase1_study_path import (
    CapturedEncoderReference,
    PanTiltWaypoint,
    Phase1StudyPath,
    TorqueReleaseCanaryAcknowledgement,
)


def study_path() -> Phase1StudyPath:
    return Phase1StudyPath(
        (PanTiltWaypoint(0.0, 180.0),),
        TorqueReleaseCanaryAcknowledgement(
            "TORQUE_RELEASE_CANARY_OK",
            "2026-10-04T00:00:00+00:00",
        ),
    )


def captured_reference() -> CapturedEncoderReference:
    return CapturedEncoderReference(0, 0, 1.0, "2026-10-04T00:00:01+00:00")
