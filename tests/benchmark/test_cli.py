from __future__ import annotations

import json

import pytest

import gimbal_benchmark as cli


def test_the_two_inputs_and_an_explicit_mode_are_required() -> None:
    for argv in ([], ["--t-ref", "5", "--simulate"], ["--points", "5", "--simulate"], ["--t-ref", "5", "--points", "5"]):
        with pytest.raises(SystemExit) as caught:
            cli.main(argv)
        assert caught.value.code == 2


def test_the_cli_exposes_no_motion_limit_options() -> None:
    options = {option for action in cli._parser()._actions for option in action.option_strings}
    assert options == {"-h", "--help", "--t-ref", "--points", "--simulate", "--execute", "--seed", "--out", "--url", "--power-url", "--imu-ssh"}


def test_a_simulated_run_writes_one_json_file(tmp_path, capsys) -> None:
    assert cli.main(["--t-ref", "5", "--points", "4", "--simulate", "--out", str(tmp_path)]) == 0
    (written,) = list(tmp_path.iterdir())
    assert written.name.startswith("gimbal-benchmark-") and written.name.endswith("-tref5-n4.json")
    record = json.loads(written.read_text())
    assert record["outcome"] == "completed" and record["inputs"] == {"t_ref_s": 5.0, "points": 4}
    assert f"recorded {written}" in capsys.readouterr().out


def test_an_explicit_json_path_is_used_as_is(tmp_path) -> None:
    target = tmp_path / "deep" / "mine.json"
    assert cli.main(["--t-ref", "5", "--points", "3", "--simulate", "--out", str(target)]) == 0
    assert target.exists()


def test_refusals_exit_with_code_2_and_say_why(tmp_path, capsys) -> None:
    assert cli.main(["--t-ref", "5", "--points", "99", "--simulate", "--out", str(tmp_path)]) == 2
    assert "points must be" in capsys.readouterr().err
    assert cli.main(["--t-ref", "-1", "--points", "3", "--simulate", "--out", str(tmp_path)]) == 2
    assert "t_ref must be" in capsys.readouterr().err
    assert not list(tmp_path.iterdir())
