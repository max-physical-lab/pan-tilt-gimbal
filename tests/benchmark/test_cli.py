from __future__ import annotations

import json

import pytest

import gimbal_benchmark as cli


def test_the_two_inputs_and_an_explicit_mode_are_required() -> None:
    for argv in ([], ["run"], ["run", "--t-ref", "5", "--simulate"], ["run", "--points", "5", "--simulate"], ["run", "--t-ref", "5", "--points", "5"],
                 ["run", "--t-ref", "5", "--points", "5", "--curve", "spiral", "--simulate"], ["run", "--t-ref", "5", "--curve", "loop", "--simulate"]):
        with pytest.raises(SystemExit) as caught:
            cli.main(argv)
        assert caught.value.code == 2


def test_the_cli_exposes_no_motion_limit_options() -> None:
    run = cli._parser()._subparsers._group_actions[0].choices["run"]
    options = {option for action in run._actions for option in action.option_strings}
    assert options == {"-h", "--help", "--t-ref", "--points", "--curve", "--simulate", "--execute", "--seed", "--out", "--url", "--power-url", "--imu-ssh", "--no-analyze", "--auto-return-hz", "--f5-hz"}


def test_a_simulated_run_goes_from_parameters_to_graphs(tmp_path, capsys) -> None:
    assert cli.main(["run", "--t-ref", "5", "--points", "4", "--simulate", "--out", str(tmp_path)]) == 0
    names = sorted(p.name for p in tmp_path.iterdir())
    assert len(names) == 4 and all(n.startswith("gimbal-benchmark-") and "-tref5-n4" in n for n in names)
    assert {n.rsplit("-n4", 1)[1] for n in names} == {".json", ".analysis.json", "-trajectory.png", "-encoder-interval.png"}
    record = json.loads(next(p for p in tmp_path.iterdir() if p.name.endswith("n4.json")).read_text())
    assert record["outcome"] == "completed" and record["inputs"] == {"t_ref_s": 5.0, "points": 4}
    out = capsys.readouterr().out
    assert "recorded" in out and "tracking:" in out and "-trajectory.png" in out


def test_a_simulated_curve_run_names_its_files_after_the_curve(tmp_path, capsys) -> None:
    assert cli.main(["run", "--t-ref", "3", "--curve", "spiral", "--simulate", "--out", str(tmp_path)]) == 0
    assert any(p.name.endswith("-tref3-spiral.json") for p in tmp_path.iterdir())
    assert "curve spiral" in capsys.readouterr().out


def test_an_explicit_json_path_is_used_as_is_and_analysis_can_be_skipped(tmp_path) -> None:
    target = tmp_path / "deep" / "mine.json"
    assert cli.main(["run", "--t-ref", "5", "--points", "3", "--simulate", "--out", str(target), "--no-analyze"]) == 0
    assert [p.name for p in target.parent.iterdir()] == ["mine.json"]


def test_analyze_redoes_the_analysis_of_a_recorded_run(tmp_path, sim_record_path, capsys) -> None:
    assert cli.main(["analyze", str(sim_record_path), "--out", str(tmp_path)]) == 0
    assert sorted(p.name for p in tmp_path.iterdir()) == ["run-encoder-interval.png", "run-trajectory.png", "run.analysis.json"]
    summary = json.loads((tmp_path / "run.analysis.json").read_text())
    assert summary["run"]["points"] == 5 and set(summary) >= {"tracking", "f5", "encoder_intervals", "imu", "power"}
    assert cli.main(["analyze", str(sim_record_path), "--out", str(tmp_path / "metrics-only"), "--no-plots"]) == 0
    assert [p.name for p in (tmp_path / "metrics-only").iterdir()] == ["run.analysis.json"]
    assert "tracking:" in capsys.readouterr().out


def test_refusals_exit_with_code_2_and_say_why(tmp_path, capsys) -> None:
    assert cli.main(["run", "--t-ref", "5", "--points", "99", "--simulate", "--out", str(tmp_path)]) == 2
    assert "points must be" in capsys.readouterr().err
    assert cli.main(["run", "--t-ref", "-1", "--points", "3", "--simulate", "--out", str(tmp_path)]) == 2
    assert "t_ref must be" in capsys.readouterr().err
    assert cli.main(["analyze", str(tmp_path / "nope.json")]) == 2
    assert "cannot read" in capsys.readouterr().err


def test_the_traffic_settings_are_options_and_bad_values_are_refused(tmp_path, capsys) -> None:
    assert cli.main(["run", "--t-ref", "5", "--points", "3", "--simulate", "--out", str(tmp_path / "a.json"), "--no-analyze", "--auto-return-hz", "500", "--f5-hz", "300"]) == 0
    settings = json.loads((tmp_path / "a.json").read_text())["settings"]
    assert settings["auto_return_hz"] == 500.0 and settings["update_rate_hz"] == 300
    assert cli.main(["run", "--t-ref", "5", "--points", "3", "--simulate", "--out", str(tmp_path), "--auto-return-hz", "300"]) == 2
    assert "auto-return frequency" in capsys.readouterr().err
    assert cli.main(["run", "--t-ref", "5", "--points", "3", "--simulate", "--out", str(tmp_path), "--f5-hz", "250"]) == 2
    assert "F5 frequency" in capsys.readouterr().err
