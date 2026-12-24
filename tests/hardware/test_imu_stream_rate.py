"""The IMU delivery rate (`stream_hz`) is a persisted operator setting; everything downstream follows it."""

from __future__ import annotations

import json
import sys
import threading
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

sys.path.insert(0, str(Path(__file__).parents[2] / "tools"))

from gimbalctl.hardware.imu import ImuSample  # noqa: E402
from gimbalctl.hardware.imu_fifo import (  # noqa: E402
    ImuRateSettings,
    load_rate_settings,
    save_rate_settings,
)
from gimbalctl.hardware.imu_stream import ImuSampleBroadcaster, create_imu_stream_server  # noqa: E402
from gimbalctl.hardware.imu_timing import StreamTiming  # noqa: E402

from test_imu_fifo_observer import ScriptedFifoSensor, _batch, _observer  # noqa: E402
from waiting import LONGER_THAN_A_STOP, join


# ---- settings -----------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("odr", "stream", "decimation"),
    [(52, 52, 1), (104, 52, 2), (104, 104, 1), (416, 208, 2), (1660, 52, 32), (1660, 208, 8), (1660, 416, 4)],
)
def test_decimation_is_the_exact_power_of_two_ratio(odr, stream, decimation) -> None:
    assert ImuRateSettings(odr_hz=odr, stream_hz=stream).decimation == decimation


@pytest.mark.parametrize("stream", [0, 26, 50, 100, 200, 500, 833, True, 52.0])
def test_stream_rates_outside_the_whitelist_are_rejected(stream) -> None:
    with pytest.raises(ValueError, match="stream_hz"):
        ImuRateSettings(odr_hz=1660, stream_hz=stream)


def test_stream_cannot_exceed_the_sensor_rate_and_the_message_says_so() -> None:
    with pytest.raises(ValueError, match="cannot exceed odr_hz"):
        ImuRateSettings(odr_hz=104, stream_hz=208)
    base = ImuRateSettings(odr_hz=1660, stream_hz=208)
    with pytest.raises(ValueError, match="lower stream_hz too"):
        ImuRateSettings.from_mapping({"odr_hz": 104}, base=base)
    assert ImuRateSettings.from_mapping({"odr_hz": 104, "stream_hz": 52}, base=base).decimation == 2


def test_settings_view_reports_the_delivery_rate() -> None:
    document = ImuRateSettings(odr_hz=1660, stream_hz=208).as_dict()
    assert document["stream_hz"] == 208 and document["stream_decimation"] == 8
    assert document["expected_stream_hz"] == pytest.approx(1688.83 / 8, abs=0.01)


# ---- persistence and rollback safety --------------------------------------------------------


def test_the_stream_rate_lives_in_its_own_file_so_an_older_release_never_sees_it(tmp_path) -> None:
    rate, stream = tmp_path / "rate-settings.json", tmp_path / "stream-settings.json"
    save_rate_settings(rate, ImuRateSettings(odr_hz=1660, batch_ms=5, stream_hz=208), stream_path=stream)
    assert set(json.loads(rate.read_text())) == {"odr_hz", "batch_ms"}  # what a pre-stream_hz loader accepts
    assert json.loads(stream.read_text()) == {"stream_hz": 208}
    assert load_rate_settings(rate, stream_path=stream) == ImuRateSettings(odr_hz=1660, batch_ms=5, stream_hz=208)
    assert oct(stream.stat().st_mode & 0o777) == "0o600"


def test_returning_to_the_default_removes_the_stream_file(tmp_path) -> None:
    rate, stream = tmp_path / "rate-settings.json", tmp_path / "stream-settings.json"
    save_rate_settings(rate, ImuRateSettings(odr_hz=1660, stream_hz=104), stream_path=stream)
    save_rate_settings(rate, ImuRateSettings(odr_hz=1660), stream_path=stream)
    assert not stream.exists()
    assert load_rate_settings(rate, stream_path=stream).stream_hz == 52


@pytest.mark.parametrize("stored", ["{not json", '{"stream_hz": 100}', '{"stream_hz": 416}', "[]", '{"x": 1}'])
def test_an_unusable_or_inconsistent_stream_file_falls_back_to_52(tmp_path, stored) -> None:
    rate, stream = tmp_path / "rate-settings.json", tmp_path / "stream-settings.json"
    save_rate_settings(rate, ImuRateSettings(odr_hz=208))
    stream.write_text(stored, encoding="utf-8")
    assert load_rate_settings(rate, stream_path=stream) == ImuRateSettings(odr_hz=208, stream_hz=52)


def test_extra_keys_in_the_rate_file_are_tolerated_on_load(tmp_path) -> None:
    rate = tmp_path / "rate-settings.json"
    rate.write_text('{"odr_hz": 416, "batch_ms": 6, "future_key": 1}', encoding="utf-8")
    assert load_rate_settings(rate) == ImuRateSettings(odr_hz=416, batch_ms=6)


# ---- derived timing ----------------------------------------------------------------------------


def test_the_reference_rate_reproduces_the_original_constants() -> None:
    timing = StreamTiming(52)
    assert (timing.rate_window_samples, timing.summary_window_samples) == (104, 104)
    assert (timing.baseline_window_samples, timing.edge_samples, timing.capture_flush_samples) == (520, 40, 52)
    assert timing.gate_band_hz == (45.0, 58.0)
    assert timing.probe_samples == 20 and timing.gate_gap_seconds == 1.5 / 52


def test_faster_streams_scale_every_count_with_the_rate() -> None:
    timing = StreamTiming(208)
    assert (timing.rate_window_samples, timing.baseline_window_samples) == (416, 2080)
    assert (timing.edge_samples, timing.capture_flush_samples, timing.probe_samples) == (160, 208, 208)
    low, high = timing.gate_band_hz
    assert low == pytest.approx(211.1 * 0.85, rel=1e-3) and high == pytest.approx(211.1 * 1.15, rel=1e-3)
    assert timing.gap_seconds == pytest.approx(1.5 / 211.1, rel=1e-3)
    with pytest.raises(ValueError):
        StreamTiming(100)


# ---- broadcaster ---------------------------------------------------------------------------------


def _sample(moment: float) -> ImuSample:
    return ImuSample(monotonic=moment, gyro_dps=(0.0, 0.0, 0.0), accel_g=(0.0, 0.0, 1.0),
                     gyro_monotonic=moment, accel_monotonic=moment)


def test_events_carry_the_rate_and_an_epoch_that_moves_when_the_rate_changes() -> None:
    stream = ImuSampleBroadcaster()
    assert stream.publish(_sample(1.0))["stream_hz"] == 52
    assert stream.snapshot()["rate_epoch"] == 0
    stream.set_stream_rate(208)
    payload = stream.publish(_sample(2.0))
    assert (payload["stream_hz"], payload["rate_epoch"]) == (208, 1)
    stream.set_stream_rate(208)
    assert stream.snapshot()["rate_epoch"] == 1  # no change, no new epoch


def test_a_rate_change_is_not_counted_as_lost_samples() -> None:
    stream = ImuSampleBroadcaster()
    stream.publish(_sample(1.0))
    stream.set_stream_rate(104)
    stream.publish(_sample(5.0))
    assert stream.snapshot()["gyro_gap_estimate"] == 0
    stream.publish(_sample(5.5))  # a real half-second hole at 104 Hz
    assert stream.snapshot()["gyro_gap_estimate"] > 40


def test_subscriber_depth_follows_the_rate_but_never_needs_a_bigger_queue() -> None:
    stream = ImuSampleBroadcaster(queue_size=4)
    early = stream.subscribe()
    stream.set_stream_rate(208)  # limit 16: allocated up front at the 416 Hz depth
    for index in range(40):
        stream.publish(_sample(float(index)))
    assert early.qsize() == 16
    assert early.get_nowait()[1] > 0  # the oldest samples were dropped and counted
    assert early.maxsize == 32


def test_the_rate_averages_derive_from_the_stream_window() -> None:
    stream = ImuSampleBroadcaster(stream_hz=208)
    for index in range(500):
        stream.publish(_sample(index / 211.0))
    assert stream.snapshot()["observed_rate_hz"] == pytest.approx(211.0, rel=0.01)


# ---- observer ----------------------------------------------------------------------------------------


def test_a_faster_stream_reduces_by_the_smaller_ratio(tmp_path) -> None:
    instance = _observer(tmp_path)
    settings = ImuRateSettings(odr_hz=1660, batch_ms=2, stream_hz=208)
    instance.rate_settings = settings
    instance.sample_stream.set_stream_rate(208)
    sensor = ScriptedFifoSensor(instance, settings, [_batch(8) for _ in range(16)])
    subscriber = instance.sample_stream.subscribe()
    instance._sample_loop(sensor)
    assert subscriber.qsize() == 15  # 128 sets / 8 per block = 16 blocks; the first only primes the triangular window
    assert instance._baseline_window.maxlen == 2080 and instance._latest_1s.maxlen == 416


def test_the_journal_event_buffer_does_not_grow_with_the_stream_rate(tmp_path) -> None:
    instance = _observer(tmp_path)
    assert instance.recent_raw.maxlen == 104


@pytest.fixture
def control_server(tmp_path):
    instance = _observer(tmp_path)
    instance.rate_settings = ImuRateSettings(odr_hz=1660)
    server = create_imu_stream_server(instance.sample_stream, port=0, control=instance)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield instance, f"http://127.0.0.1:{server.server_address[1]}"
    server.shutdown()
    server.server_close()
    join(thread)


def _call(url: str, body: object | None = None):
    data = None if body is None else json.dumps(body).encode()
    request = Request(url, data=data, method="GET" if data is None else "POST")
    try:
        with urlopen(request, timeout=LONGER_THAN_A_STOP) as response:
            return response.status, json.loads(response.read())
    except HTTPError as exc:
        return exc.code, json.loads(exc.read())


def test_the_settings_endpoint_changes_and_persists_the_stream_rate(control_server) -> None:
    instance, base = control_server
    status, document = _call(f"{base}/settings")
    assert status == 200 and document["supported_stream_hz"] == [52, 104, 208, 416]
    status, document = _call(f"{base}/settings", {"stream_hz": 208})
    assert status == 200 and document["stream_hz"] == 208 and instance.reconfigure_event.is_set()
    assert json.loads(instance.stream_settings_path.read_text()) == {"stream_hz": 208}
    assert set(json.loads(instance.settings_path.read_text())) == {"odr_hz", "batch_ms"}
    assert instance.rate_status()["stream_hz"] == 208
    assert _call(f"{base}/settings", {"stream_hz": 200})[0] == 400
    assert instance.rate_settings.stream_hz == 208


def test_a_sensor_rate_below_the_stream_rate_is_refused_with_the_reason(control_server) -> None:
    instance, base = control_server
    instance.rate_settings = ImuRateSettings(odr_hz=1660, stream_hz=208)
    status, document = _call(f"{base}/settings", {"odr_hz": 104})
    assert status == 400 and "lower stream_hz too" in document["message"]
    assert instance.rate_settings.odr_hz == 1660


def test_changes_are_refused_during_raw_capture_a_live_experiment_and_right_after_a_change(control_server) -> None:
    instance, base = control_server
    instance._raw_request = 5.0
    assert _call(f"{base}/settings", {"stream_hz": 104})[0] == 409
    instance._raw_request = None
    instance.api.snapshot = lambda: ({"gimbal": {"experiment": {"state": "running"}}}, [], None)
    status, document = _call(f"{base}/settings", {"stream_hz": 104})
    assert status == 409 and "experiment" in document["message"]
    instance.api.snapshot = lambda: ({"gimbal": {"experiment": {"state": "idle"}}}, [], None)
    assert _call(f"{base}/settings", {"stream_hz": 104})[0] == 200
    status, document = _call(f"{base}/settings", {"stream_hz": 208})
    assert status == 409 and "just changed" in document["message"]
    instance._last_settings_change = time.monotonic() - 3.0
    assert _call(f"{base}/settings", {"stream_hz": 208})[0] == 200
    assert _call(f"{base}/settings", {"stream_hz": 208})[0] == 200  # an unchanged request is never refused


# ---- chart history ------------------------------------------------------------------------------


def _feed(instance, count: int, *, start: float = 1000.0, hz: float = 52.0, gyro=(1.0, 2.0, 3.0), accel=(0.0, 0.0, 1.0)):
    instance._begin_windows()
    for index in range(count):
        moment = start + index / hz
        instance._ingest(ImuSample(monotonic=moment, gyro_dps=gyro, accel_g=accel,
                                   gyro_monotonic=moment, accel_monotonic=moment))


def test_history_serves_each_signal_with_the_rate_and_identity(control_server) -> None:
    instance, base = control_server
    _feed(instance, 104)
    status, document = _call(f"{base}/history?signal=gyro&window=60&max_points=50")
    assert status == 200
    assert document["unit"] == "dps" and document["axes"] == ["x", "y", "z"]
    assert document["source_id"] == instance.sample_stream.source_id
    assert (document["stream_hz"], document["rate_epoch"]) == (52, 0)
    assert document["series"]["y"]["mean"][0] == pytest.approx(2.0, abs=1e-4)
    assert document["cursor"] == pytest.approx(1000.0 + 103 / 52.0)
    accel = _call(f"{base}/history?signal=accel&max_points=10")[1]
    assert accel["unit"] == "g" and accel["series"]["z"]["mean"][0] == pytest.approx(1.0, abs=1e-4)


def test_history_cursor_returns_only_newer_samples_and_follows_a_rate_change(control_server) -> None:
    instance, base = control_server
    _feed(instance, 52)
    cursor = _call(f"{base}/history?window=60&max_points=500")[1]["cursor"]
    instance.sample_stream.set_stream_rate(208)
    _feed(instance, 208, start=1002.0, hz=208.0)
    document = _call(f"{base}/history?window=60&max_points=500&since={cursor!r}")[1]
    assert document["stream_hz"] == 208 and document["rate_epoch"] == 1
    assert len(document["t"]) == 208 and document["t"][0] > cursor


def test_history_marks_unmeasured_channels_with_null_in_polling_mode(control_server) -> None:
    instance, base = control_server
    instance._begin_windows()
    for index in range(20):
        moment = 500.0 + index * 0.01
        instance._ingest(ImuSample(monotonic=moment, gyro_dps=(1.0, 1.0, 1.0) if index % 2 else None,
                                   accel_g=None if index % 2 else (0.0, 0.0, 1.0),
                                   gyro_monotonic=moment if index % 2 else None,
                                   accel_monotonic=None if index % 2 else moment))
    gyro = _call(f"{base}/history?signal=gyro&max_points=20")[1]["series"]["x"]["mean"]
    assert gyro.count(None) == 10 and gyro.count(1.0) == 10


@pytest.mark.parametrize(
    "query",
    ["signal=temperature", "window=0", "window=abc", "max_points=0", "max_points=100000", "since=nan", "bogus=1"],
)
def test_history_rejects_bad_queries(control_server, query) -> None:
    _instance, base = control_server
    assert _call(f"{base}/history?{query}")[0] == 400


def test_a_history_failure_is_counted_and_samples_still_flow(control_server) -> None:
    instance, base = control_server
    subscriber = instance.sample_stream.subscribe()

    def broken(*_args):
        raise RuntimeError("history bug")

    instance._history.append = broken
    _feed(instance, 5)
    assert instance.rate_status()["history_errors"] == 5 and subscriber.qsize() == 5
