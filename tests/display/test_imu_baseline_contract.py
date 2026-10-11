"""The IMU observer's status file must carry what the TFT attitude estimator reads from it."""

from __future__ import annotations

import importlib.util
import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

TOOLS = Path(__file__).parents[2] / "tools"
sys.path.insert(0, str(TOOLS))

import gimbal_imu_observer as observer  # noqa: E402
from gimbalctl.display.attitude import RelativeAttitudeEstimator  # noqa: E402
from gimbalctl.display.sources import PanRateTracker  # noqa: E402

_SPEC = importlib.util.spec_from_file_location("gimbal_tft_display", TOOLS / "gimbal_tft_display.py")
assert _SPEC is not None and _SPEC.loader is not None
display = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = display
_SPEC.loader.exec_module(display)


class _Source:
    def __init__(self, payload: dict) -> None:
        self.payload = payload

    def snapshot(self):
        return self.payload, 0.1, None


class _Stream:
    def __init__(self, samples: list[dict]) -> None:
        self.pending = samples
        self.samples = SimpleNamespace(qsize=lambda: 0)

    def status(self):
        return SimpleNamespace(
            source_id="imu-a", connected=True, error=None,
            dropped_local_samples=0, received_samples=len(self.pending), reconnects=0,
        )

    def drain(self):
        pending, self.pending = self.pending, []
        return [(sample, sample["gyro_monotonic"]) for sample in pending]


def _write_observer_status(tmp_path: Path, gravity: tuple[float, float, float] | None) -> Path:
    """Status written by the real observer writer, with a baseline whose gravity is `gravity`."""
    status_path = tmp_path / "status.json"
    instance = observer.Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "events.jsonl",
        runtime_dir=tmp_path / "runtime",
        status_path=status_path,
    )
    now = time.monotonic()
    instance.baseline_gyro = (0.1, -0.1, 0.0)
    instance.baseline_gravity = gravity
    instance.sensor_state = "sampling_52hz"
    instance.latest_summary = {"gyro_data_fresh": True, "accel_data_fresh": True, "metrics": {}}
    instance.last_sample_monotonic = now
    instance._begin_windows()
    instance._window_start = now - 5.0
    instance._observe_window = lambda *_args: None
    instance._close_window_if_due(now)
    assert status_path.exists()
    return status_path


def _collector(status_path: Path) -> display.TelemetryCollector:
    base = time.monotonic()
    samples = [
        {
            "source_id": "imu-a", "sequence": sequence, "dropped_before": 0,
            "gyro_monotonic": base - (3 - sequence) * 0.02,
            "accel_monotonic": base - (3 - sequence) * 0.02,
            "gyro_dps": (0.0, 0.0, 0.0), "accel_g": (0.0, 0.0, 1.0),
        }
        for sequence in (1, 2, 3)
    ]
    collector = object.__new__(display.TelemetryCollector)
    collector.gimbal = _Source({
        "status": "ok",
        "gimbal": {
            "status_age_seconds": 0.1,
            "motor_power": {"enabled": True},
            "axes": [{"node_id": 1, "online": True, "encoder_cumulative_degrees": 1.0}],
            "can_transport": {"state": "ready"},
            "system_health": {"age_seconds": 0.1, "tailscale_backend": "Running"},
        },
    })
    collector.fan = _Source({"status": "ok", "fan": {"enabled": True, "mode": "auto"}})
    collector.imu_status_path = status_path
    collector.host = SimpleNamespace(sample=lambda: {})
    collector.attitude_estimator = RelativeAttitudeEstimator()
    collector.pan_rate_tracker = PanRateTracker()
    collector.imu_stream = _Stream(samples)
    return collector


def test_observer_status_carries_the_gravity_reference_the_display_needs(tmp_path) -> None:
    status = json.loads(_write_observer_status(tmp_path, (0.01, -0.02, 0.99)).read_text(encoding="utf-8"))

    assert status["baseline_valid"] is True
    assert status["baseline_gravity_g"] == [0.01, -0.02, 0.99]


def test_display_computes_attitude_from_the_real_observer_status(tmp_path) -> None:
    collector = _collector(_write_observer_status(tmp_path, (0.0, 0.0, 1.0)))

    attitude = collector.collect()["imu"]["attitude"]

    assert attitude["quality"] != "uncalibrated"
    assert attitude["roll_degrees"] is not None and abs(attitude["roll_degrees"]) < 1e-6
    assert attitude["pitch_degrees"] is not None and abs(attitude["pitch_degrees"]) < 1e-6


def test_valid_baseline_without_gravity_is_reported_as_a_contract_break(tmp_path) -> None:
    collector = _collector(_write_observer_status(tmp_path, None))

    attitude = collector.collect()["imu"]["attitude"]

    assert attitude["quality"] == "uncalibrated"
    assert attitude["reason"] == "baseline_gravity_missing"
    assert attitude["roll_degrees"] is None


def test_chart_history_is_bucketed_once_per_refresh_window_not_every_collect(tmp_path) -> None:
    collector = _collector(_write_observer_status(tmp_path, (0.0, 0.0, 1.0)))

    first = collector.collect()["history"]
    second = collector.collect()["history"]

    assert second is first
