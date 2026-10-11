from __future__ import annotations

import json

import pytest

from benchmark.port import AXES, BenchmarkError
from benchmark.runner import BASELINE_SECONDS, DEFAULT_AUTO_RETURN_HZ, DEFAULT_F5_HZ, DWELL_SECONDS, SCHEMA, auto_return_period_ms, run_benchmark
from benchmark.sim import SimGimbal


def _run(tmp_path, port=None, *, t_ref_s=6.0, points=6, seed=3):
    out = tmp_path / "run.json"
    run_benchmark(port or SimGimbal(), out, t_ref_s=t_ref_s, points=points, seed=seed)
    return json.loads(out.read_text())


def test_a_run_records_the_plan_and_every_time_series(tmp_path) -> None:
    record = _run(tmp_path)
    assert record["schema"] == SCHEMA and record["outcome"] == "completed" and record["inputs"] == {"t_ref_s": 6.0, "points": 6}
    assert len(record["points"]) == 6 and len(record["plan"]["waypoint_times_s"]) == 7
    duration = record["plan"]["duration_seconds"]
    labels = [e["label"] for e in record["events"]]
    assert labels == ["reference_captured", "path_request", "path_started", "path_end_expected", "path_idle", "dwell_end"]
    for node in ("1", "2"):
        rows = record["encoder"][node]
        assert rows[0]["raw_encoder_counts_0x35"] and rows[-1]["monotonic"] - rows[0]["monotonic"] >= duration  # the whole path is covered
        assert len(rows) / (rows[-1]["monotonic"] - rows[0]["monotonic"]) == pytest.approx(250.0, rel=0.02)
        assert record["commands"][node] and record["counts"]["encoder"][node] == len(rows)
    assert len(record["imu"]) / (record["imu"][-1]["monotonic"] - record["imu"][0]["monotonic"]) == pytest.approx(52.8, rel=0.02)
    assert record["power"] and record["counts"]["gap_rows"] == {"encoder": 0, "commands": 0}
    assert record["clock"]["client_minus_device_s"] == pytest.approx(0.0, abs=0.05)
    first, last = (e["t"] for e in record["events"] if e["label"] in ("reference_captured", "dwell_end"))
    assert last - first >= BASELINE_SECONDS + duration + DWELL_SECONDS
    assert record["settings"]["update_rate_hz"] == DEFAULT_F5_HZ and record["settings"]["auto_return_hz"] == DEFAULT_AUTO_RETURN_HZ and all(line.endswith("ok") for line in record["teardown"])


def test_t_ref_alone_scales_the_motion_in_time(tmp_path) -> None:
    slow, fast = _run(tmp_path, t_ref_s=8.0), _run(tmp_path, t_ref_s=4.0)
    assert slow["points"] == fast["points"]
    assert slow["plan"]["duration_seconds"] == pytest.approx(2.0 * fast["plan"]["duration_seconds"], rel=1e-9)


def test_the_run_never_touches_a_motion_limit(tmp_path) -> None:
    called: list[str] = []

    class Spy(SimGimbal):
        def __getattribute__(self, name):
            if not name.startswith("_") and name not in ("now", "log"):
                called.append(name)
            return super().__getattribute__(name)

    _run(tmp_path, Spy())
    assert called and not [name for name in called if "limit" in name or name in ("preview", "retarget")]


def test_a_refused_path_still_leaves_a_record_and_a_released_gimbal(tmp_path) -> None:
    class Refusing(SimGimbal):
        def start_path(self, waypoints, t_ref_s, rate_hz):
            return {"status": "blocked", "reason": "fewer than 5 position updates per segment"}

    sim = Refusing()
    with pytest.raises(BenchmarkError, match="did not start the path"):
        run_benchmark(sim, tmp_path / "run.json", t_ref_s=0.01, points=3)
    record = json.loads((tmp_path / "run.json").read_text())
    assert record["outcome"] == "aborted" and "fewer than 5" in record["reason"] and record["events"][-1]["label"] == "abort"
    assert not any(sim._ref.values()) and sim.path_state() is None and not (tmp_path / "run.json.part").exists()


def test_ctrl_c_mid_path_stops_releases_and_keeps_the_data(tmp_path) -> None:
    class Interrupted(SimGimbal):
        def sleep(self, seconds):
            super().sleep(seconds)
            if self._planner is not None and self.now - self._t0 > 3.0:
                raise KeyboardInterrupt

    sim = Interrupted()
    with pytest.raises(KeyboardInterrupt):
        run_benchmark(sim, tmp_path / "run.json", t_ref_s=6.0, points=4)
    record = json.loads((tmp_path / "run.json").read_text())
    assert record["outcome"] == "aborted" and record["counts"]["encoder"]["1"] > 0
    assert sim.path_state() is None and not any(sim._ref.values())


def test_a_dropped_enable_ack_during_setup_is_retried(tmp_path) -> None:
    class Flaky(SimGimbal):
        lost = 1

        def confirm_enabled(self):
            if self.lost:
                self.lost -= 1
                self._enabled[1] = False
            super().confirm_enabled()
            
        def enable_axis(self, node):
            super().enable_axis(node)

    record = _run(tmp_path, Flaky())
    assert record["outcome"] == "completed" and len(record["notes"]) == 1 and "enable ack" in record["notes"][0]


def test_invalid_inputs_are_refused_before_anything_moves(tmp_path) -> None:
    sim = SimGimbal()
    for kwargs in ({"t_ref_s": 0.0, "points": 3}, {"t_ref_s": -2.0, "points": 3}, {"t_ref_s": 5.0, "points": 0}, {"t_ref_s": 5.0, "points": 65}):
        with pytest.raises(BenchmarkError):
            run_benchmark(sim, tmp_path / "x.json", **kwargs)
    assert not any(sim._ref.values()) and not list(tmp_path.iterdir())


def test_preflight_blocks_an_unpowered_gimbal(tmp_path) -> None:
    with pytest.raises(BenchmarkError, match="preflight failed.*motor power"):
        run_benchmark(SimGimbal(powered=False), tmp_path / "x.json", t_ref_s=5.0, points=3)
    assert AXES and not list(tmp_path.iterdir())


def test_the_two_traffic_settings_reach_the_gimbal_and_the_record(tmp_path) -> None:
    sim = SimGimbal()
    out = tmp_path / "run.json"
    run_benchmark(sim, out, t_ref_s=6.0, points=3, f5_hz=100, auto_return_hz=125)
    record = json.loads(out.read_text())
    assert record["settings"]["update_rate_hz"] == 100 and record["settings"]["encoder_period_ms"] == 8 and record["settings"]["auto_return_hz"] == 125.0
    rows = record["commands"]["1"]
    path_rows = [r for r in rows if r.get("path_id")]
    assert len(path_rows) / (path_rows[-1]["monotonic"] - path_rows[0]["monotonic"]) == pytest.approx(100.0, rel=0.02)
    encoder = record["encoder"]["1"]
    assert len(encoder) / (encoder[-1]["monotonic"] - encoder[0]["monotonic"]) == pytest.approx(125.0, rel=0.02)
    assert record["path_response"]["path"]["duration_seconds"] == pytest.approx(record["plan"]["duration_seconds"])


@pytest.mark.parametrize("hz, period", [(250, 4), (1000, 1), (500, 2), (200, 5), (125, 8), (333.3, 3), (50, 20)])
def test_auto_return_frequencies_the_servo_can_produce(hz, period) -> None:
    assert auto_return_period_ms(hz) == period


@pytest.mark.parametrize("hz", [0, -5, 300, 1500, 270, float("nan"), float("inf")])
def test_auto_return_frequencies_it_cannot_are_refused_not_rounded(hz) -> None:
    with pytest.raises(BenchmarkError, match="auto-return frequency"):
        auto_return_period_ms(hz)


def test_unsupported_f5_rates_and_bad_settings_are_refused_before_anything_moves(tmp_path) -> None:
    sim = SimGimbal()
    for kwargs in ({"f5_hz": 250}, {"f5_hz": 1000}, {"f5_hz": 0}, {"auto_return_hz": 300.0}):
        with pytest.raises(BenchmarkError):
            run_benchmark(sim, tmp_path / "x.json", t_ref_s=5.0, points=3, **kwargs)
    assert not any(sim._ref.values()) and not list(tmp_path.iterdir())
