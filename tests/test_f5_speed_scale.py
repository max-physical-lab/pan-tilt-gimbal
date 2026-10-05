from __future__ import annotations

import pytest

from gimbalctl.f5_speed_scale import duration_study_f5_command_scale


def test_duration_study_f5_scale_preserves_existing_calibration() -> None:
    assert duration_study_f5_command_scale(1, 15.0, 16) == pytest.approx(1.0)
    assert duration_study_f5_command_scale(2, 15.0, 16) == pytest.approx(0.9)
    assert duration_study_f5_command_scale(2, 30.0, 16, policy="nominal") == 1.0
    assert duration_study_f5_command_scale(2, 15.0, 8) == pytest.approx(0.8)


@pytest.mark.parametrize(
    ("axis", "cap", "subdivision", "policy"),
    [
        (3, 15.0, 16, "conservative"),
        (1, 0.0, 16, "conservative"),
        (1, float("nan"), 16, "conservative"),
        (1, 15.0, 0, "conservative"),
        (1, 15.0, 16, "unsupported"),
    ],
)
def test_duration_study_f5_scale_rejects_invalid_inputs(
    axis: int,
    cap: float,
    subdivision: int,
    policy: str,
) -> None:
    with pytest.raises(ValueError):
        duration_study_f5_command_scale(
            axis,
            cap,
            subdivision,
            policy=policy,
        )
