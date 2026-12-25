from __future__ import annotations

import json
import random
import struct

import pytest

from gimbalctl.hardware.imu_fifo import (
    ODR_CODES,
    ODR_NOMINAL_HZ,
    TriangleReducer,
    FifoClock,
    ImuRateSettings,
    decode_fifo_sets,
    load_rate_settings,
    save_rate_settings,
    sets_in,
)


@pytest.mark.parametrize(
    ("odr", "code", "decimation"),
    [(104, 0x4, 2), (416, 0x6, 8), (1660, 0x8, 32)],
)
def test_settings_map_to_sensor_codes_and_stream_decimation(odr, code, decimation) -> None:
    settings = ImuRateSettings(odr_hz=odr)
    assert (settings.odr_code, settings.decimation) == (code, decimation)
    assert ODR_CODES[odr] == code


@pytest.mark.parametrize("bad", [0, 52, 53, 3330, -1, True])
def test_settings_reject_values_outside_the_whitelist(bad) -> None:
    with pytest.raises(ValueError):
        ImuRateSettings.from_mapping({"odr_hz": bad})


def test_settings_reject_unknown_keys_and_bad_batches() -> None:
    with pytest.raises(ValueError, match="unknown"):
        ImuRateSettings.from_mapping({"odr_hz": 104, "fs": 2000})
    with pytest.raises(ValueError, match="batch_ms"):
        ImuRateSettings(odr_hz=104, batch_ms=1)
    with pytest.raises(ValueError, match="batch_ms"):
        ImuRateSettings(odr_hz=104, batch_ms=21)
    with pytest.raises(ValueError, match="JSON object"):
        ImuRateSettings.from_mapping([104])


def test_partial_update_keeps_the_other_field() -> None:
    base = ImuRateSettings(odr_hz=208, batch_ms=8)
    assert ImuRateSettings.from_mapping({"odr_hz": 416}, base=base) == ImuRateSettings(odr_hz=416, batch_ms=8)


def test_settings_persist_atomically_and_default_when_absent(tmp_path) -> None:
    path = tmp_path / "state" / "rate-settings.json"
    assert load_rate_settings(path) == ImuRateSettings()
    save_rate_settings(path, ImuRateSettings(odr_hz=1660, batch_ms=4))
    assert load_rate_settings(path) == ImuRateSettings(odr_hz=1660, batch_ms=4)
    assert oct(path.stat().st_mode & 0o777) == "0o600"
    assert not list(path.parent.glob(".*.tmp"))
    path.write_text("{not json", encoding="utf-8")
    with pytest.raises(json.JSONDecodeError):
        load_rate_settings(path)


def test_a_saved_rate_that_no_longer_exists_loads_as_the_default(tmp_path) -> None:
    path = tmp_path / "rate-settings.json"
    path.write_text('{"odr_hz": 52, "batch_ms": 8}', encoding="utf-8")
    assert load_rate_settings(path) == ImuRateSettings(batch_ms=8)


def test_fifo_blocks_decode_to_whole_signed_sets() -> None:
    block = struct.pack("<12h", 1, -2, 3, -4, 5, -6, 7, 8, 9, 10, 11, 12)
    assert decode_fifo_sets(block) == [(1, -2, 3, -4, 5, -6), (7, 8, 9, 10, 11, 12)]
    with pytest.raises(ValueError, match="whole number"):
        decode_fifo_sets(block[:-2])
    assert sets_in(13) == 2


def _simulate_reads(ratio: float, jitter: float, latency: float, seconds: float, seed: int = 0):
    random.seed(seed)
    period = 1 / (ODR_NOMINAL_HZ[1660] * ratio)
    clock = FifoClock(ODR_NOMINAL_HZ[1660])
    start, produced, now = 100.0, 0, 100.0
    errors: list[float] = []
    stamped: list[float] = []
    while now < start + seconds:
        now += 0.005 + random.uniform(-0.0005, jitter)
        available = int((now - start) / period)
        if available <= produced:
            continue
        times = clock.stamp(now + latency, available - produced)
        errors += [t - (start + (produced + i + 1) * period) for i, t in enumerate(times)]
        stamped += times
        produced = available
    return clock, period, errors, stamped


@pytest.mark.parametrize(("ratio", "jitter", "latency"), [(1.0150, 0.002, 0.0015), (1.0110, 0.006, 0.002)])
def test_clock_recovers_the_true_sample_period_despite_scheduler_jitter(ratio, jitter, latency) -> None:
    clock, period, errors, stamped = _simulate_reads(ratio, jitter, latency, seconds=40)
    settled = errors[len(errors) // 5:]
    assert abs(clock.period / period - 1) < 3e-4
    # Absolute lag is the read latency; the spread (what spectra depend on) stays tens of microseconds.
    assert max(settled) - min(settled) < 150e-6
    assert 0 < min(settled) < 0.004
    steps = [b - a for a, b in zip(stamped[len(stamped) // 5:], stamped[len(stamped) // 5 + 1:])]
    assert min(steps) > 0.97 * period and max(steps) < 1.03 * period


def test_clock_timestamps_stay_strictly_increasing_across_a_reset() -> None:
    clock = FifoClock(ODR_NOMINAL_HZ[416])
    first = clock.stamp(10.0, 5)
    clock.reset()
    second = clock.stamp(10.1, 5)
    assert first == sorted(set(first)) and second == sorted(set(second))
    assert clock.stamp(10.2, 0) == []


def test_triangle_reducer_stamps_each_output_at_its_peak_weight_set() -> None:
    reducer = TriangleReducer(4)
    sets = [(i, -100, 0, 0, 0, 16384) for i in range(14)]
    times = [float(i) for i in range(14)]
    out = reducer.push(sets, times, read_seconds=0.002)
    assert len(out) == 2  # 12 of 14 sets consumed; the first block only primes the window; two remain buffered
    # A linear input comes out at the window's centre, the last set of a block (3 and 7).
    assert [o.monotonic for o in out] == [3.0, 7.0]
    assert out[0].gyro_dps[0] == pytest.approx(3.0 * 0.00875)
    assert out[1].gyro_dps[0] == pytest.approx(7.0 * 0.00875)
    assert out[0].gyro_raw == (3, -100, 0) and out[0].i2c_read_seconds == 0.002
    assert len(reducer.push(sets[:2], times[:2])) == 1  # the buffered sets complete the next block
    reducer.reset()
    assert reducer.push(sets[:7], times[:7]) == []


@pytest.mark.parametrize("factor,batch", [(4, 8), (8, 38), (32, 8), (32, 38), (2, 7), (1, 5)])
def test_every_triangle_average_of_a_constant_input_is_that_constant_whatever_the_batching(factor: int, batch: int) -> None:
    """The weights sum to one and a mid-batch emit must not strand later sets of the same batch."""
    reducer = TriangleReducer(factor)
    constant = (1000, -2000, 300, 40, -16384, 5)
    out = []
    moment = 0.0
    for _ in range(40):
        out += reducer.push([constant] * batch, [moment + i for i in range(batch)])
        moment += batch
    assert len(out) == 40 * batch // factor - 1
    assert all((s.gyro_raw, s.accel_raw) == (constant[:3], constant[3:]) for s in out)


def test_triangle_reducer_removes_a_tone_at_the_output_rate_that_a_boxcar_only_attenuates() -> None:
    import math

    factor = 8
    def tone(cycles_per_block: float) -> list[float]:
        reducer = TriangleReducer(factor)
        sets = [(round(20000 * math.cos(2 * math.pi * cycles_per_block * i / factor)), 0, 0, 0, 0, 0) for i in range(factor * 60)]
        return [abs(o.gyro_raw[0]) for o in reducer.push(sets, [float(i) for i in range(len(sets))])]

    assert max(tone(1.0)) <= 2  # exactly one cycle per output period: a null of both stages
    assert max(tone(2.0)) <= 2
    assert max(tone(0.0)) == 20000  # DC passes unchanged
    near_null = max(tone(1.1))
    boxcar_gain = abs(math.sin(math.pi * 1.1) / (factor * math.sin(math.pi * 1.1 / factor)))
    assert near_null < 20000 * boxcar_gain * 0.5  # second stage squares the attenuation


def test_clock_never_stamps_a_set_after_the_read_that_returned_it_even_behind_a_backlog() -> None:
    clock = FifoClock(ODR_NOMINAL_HZ[1660])
    period = clock.period
    read = 50.0
    # A 0.2 s start-up backlog drained in capped chunks, then steady reads.
    for _ in range(5):
        read += 0.003
        assert max(clock.stamp(read, 80)) <= read
    produced_after = 0
    for index in range(2000):
        read += 0.005
        produced_after += 8
        stamps = clock.stamp(read, 8)
        assert stamps[-1] <= read, index
    assert clock.period == pytest.approx(period, rel=0.05)
