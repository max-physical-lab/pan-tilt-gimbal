from __future__ import annotations

import json

import pytest

import gimbal_benchmark as cli


def test_plan_checks_the_envelope_and_moves_nothing(capsys) -> None:
    assert cli.main(["plan", "discrete", "--profile", "normal"]) == 0
    out = capsys.readouterr().out
    assert "ideal motion time" in out and "nothing was moved" in out
    assert cli.main(["plan", "tracking", "--suite", "quick", "--slowdown", "2"]) == 0
    out = capsys.readouterr().out
    assert "figure_eight" in out and "zigzag" in out and "flown at 2x" in out and "nothing was moved" in out
    assert cli.main(["plan", "retarget"]) == 0
    assert "carrot" in capsys.readouterr().out


def test_plan_refuses_a_suite_the_envelope_cannot_hold(capsys) -> None:
    assert cli.main(["plan", "discrete", "--profile", "gentle", "--suite", "random", "--targets", "4", "--seed", "3"]) == 0
    capsys.readouterr()
    assert cli.main(["plan", "tracking", "--suite", "nope"]) == 2
    assert "unknown tracking suite" in capsys.readouterr().err
    assert cli.main(["plan", "tracking", "--slowdown", "0.5"]) == 2
    assert "slowdown" in capsys.readouterr().err


def test_a_run_needs_an_explicit_choice_between_simulating_and_moving() -> None:
    with pytest.raises(SystemExit) as caught:
        cli.main(["run", "discrete"])
    assert caught.value.code == 2


def test_simulated_run_report_and_compare_round_trip(tmp_path, capsys) -> None:
    out = str(tmp_path)
    assert cli.main(["run", "discrete", "--simulate", "--out", out, "--suite", "random", "--targets", "5", "--seed", "4"]) == 0
    assert cli.main(["run", "discrete", "--simulate", "--out", out, "--suite", "random", "--targets", "5", "--seed", "4", "--ripple-mdeg", "10"]) == 0
    capsys.readouterr()
    first, second = sorted(tmp_path.iterdir())
    assert cli.main(["report", str(first), "--json"]) == 0
    assert json.loads(capsys.readouterr().out)["summary"]["arrived_fraction"] == 1.0
    assert cli.main(["compare", str(first), str(second)]) == 0
    assert "settle_rms_mdeg" in capsys.readouterr().out
    (second / "encoder.jsonl").write_text("tampered\n")
    assert cli.main(["report", str(second)]) == 2
    assert "changed since the run was sealed" in capsys.readouterr().err


def test_a_simulated_tracking_run_scores_each_curve_against_its_plan(tmp_path, capsys) -> None:
    assert cli.main(["run", "tracking", "--simulate", "--suite", "quick", "--out", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "figure_eight" in out and "zigzag" in out and "hp8" in out
