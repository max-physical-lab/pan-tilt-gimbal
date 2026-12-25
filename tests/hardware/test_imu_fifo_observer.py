from __future__ import annotations

import json
import struct
import sys
import threading
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

TOOLS = Path(__file__).parents[2] / "tools"
sys.path.insert(0, str(TOOLS))

from gimbalctl.hardware.imu_fifo import FIFO_ACCEL_FS_BITS, FIFO_ACCEL_G_PER_LSB, RAW_RECORD_HEADER, ImuRateSettings  # noqa: E402
from gimbalctl.hardware.imu_stream import create_imu_stream_server  # noqa: E402
from imu_observer.config import (  # noqa: E402
    CTRL1_XL,
    CTRL2_G,
    CTRL3_C,
    FIFO_CTRL1,
    FIFO_CTRL3,
    FIFO_CTRL4,
    FIFO_CTRL5,
    FIFO_DATA_OUT_L,
    FIFO_REGISTERS,
    FIFO_STATUS1,
    WHO_AM_I_LSM6DS3,
    WHO_AM_I_REGISTER,
)
from imu_observer.i2c_driver import LSM6DS3  # noqa: E402

import gimbal_imu_observer as observer  # noqa: E402
from waiting import LONGER_THAN_A_STOP, join  # noqa: E402


class FakeFifoI2C:
    """Register file plus a byte FIFO behind FIFO_STATUS1/FIFO_DATA_OUT_L."""

    def __init__(self) -> None:
        self.registers = {WHO_AM_I_REGISTER: WHO_AM_I_LSM6DS3, CTRL1_XL: 0, CTRL2_G: 0, CTRL3_C: 0}
        self.registers.update({register: 0 for register in FIFO_REGISTERS})
        self.fifo = bytearray()
        self.overrun = False
        self.writes: list[tuple[int, int]] = []
        self.data_reads: list[int] = []

    def push_sets(self, sets: list[tuple[int, ...]]) -> None:
        for values in sets:
            self.fifo += struct.pack("<6h", *values)

    def read_registers(self, register: int, length: int) -> bytes:
        if register == FIFO_STATUS1:
            words = len(self.fifo) // 2
            return bytes([words & 0xFF, (words >> 8) & 0x0F | (0x40 if self.overrun else 0)])
        if register == FIFO_DATA_OUT_L:
            self.data_reads.append(length)
            chunk, self.fifo = self.fifo[:length], self.fifo[length:]
            return bytes(chunk)
        return bytes(self.registers[register + offset] for offset in range(length))

    def write_register(self, register: int, value: int) -> None:
        self.writes.append((register, value))
        self.registers[register] = value
        if register == FIFO_CTRL5 and value == 0:
            self.fifo.clear()
            self.overrun = False


def _fifo_sensor(tmp_path: Path, odr: int = 1660) -> tuple[LSM6DS3, FakeFifoI2C]:
    i2c = FakeFifoI2C()
    return LSM6DS3(i2c, tmp_path / "runtime", ImuRateSettings(odr_hz=odr)), i2c


def test_fifo_configure_sets_rate_then_enables_continuous_fifo_last(tmp_path) -> None:
    sensor, i2c = _fifo_sensor(tmp_path)
    sensor.configure()
    assert i2c.registers[CTRL2_G] == 0x80
    assert i2c.registers[CTRL1_XL] == 0x80 | FIFO_ACCEL_FS_BITS == 0x8C  # +-8 g: fan vibration clips the +-2 g range
    assert i2c.registers[CTRL3_C] == 0x44
    assert i2c.registers[FIFO_CTRL3] == 0x09 and i2c.registers[FIFO_CTRL4] == 0
    assert i2c.registers[FIFO_CTRL5] == (0x8 << 3) | 0b110
    order = [register for register, _ in i2c.writes]
    assert order[0] == FIFO_CTRL5 and i2c.writes[0][1] == 0  # bypass resets the FIFO before reconfiguring
    assert order[-1] == FIFO_CTRL5 and i2c.writes[-1][1] != 0


def test_fifo_restore_stops_the_fifo_and_returns_every_register(tmp_path) -> None:
    sensor, i2c = _fifo_sensor(tmp_path, odr=416)
    i2c.registers[FIFO_CTRL1] = 0x12  # a pre-existing value must survive a round trip
    sensor.configure()
    sensor.restore()
    assert i2c.registers[FIFO_CTRL5] == 0 and i2c.registers[CTRL1_XL] == 0 and i2c.registers[CTRL3_C] == 0
    assert i2c.registers[FIFO_CTRL1] == 0x12
    restore_writes = i2c.writes[-len(sensor.original_registers):]
    assert restore_writes[0][0] == FIFO_CTRL5  # no new FIFO writes while the rate registers are reset
    assert not sensor.state_path.exists()


def test_stale_state_file_without_fifo_registers_restores_their_reset_values(tmp_path) -> None:
    runtime = tmp_path / "runtime"
    runtime.mkdir()
    (runtime / "saved-registers.json").write_text(
        json.dumps({"who_am_i": WHO_AM_I_LSM6DS3, "registers": {str(CTRL1_XL): 0, str(CTRL2_G): 0, str(CTRL3_C): 0}}),
        encoding="utf-8",
    )
    sensor, i2c = _fifo_sensor(tmp_path)
    sensor.configure()
    assert sensor.original_registers[FIFO_CTRL5] == 0
    sensor.restore()
    assert i2c.registers[FIFO_CTRL5] == 0


def test_read_fifo_batch_takes_only_whole_sets_and_bounds_backlog(tmp_path) -> None:
    sensor, i2c = _fifo_sensor(tmp_path)
    sensor.configure()
    i2c.push_sets([(i, 0, 0, 0, 0, 0) for i in range(100)])
    i2c.fifo += b"\x01\x00\x02\x00"  # a trailing partial set stays for the next read
    batch = sensor.read_fifo_batch()
    assert len(batch.sets) == 80 and batch.backlog_sets == 20 and not batch.overrun
    assert i2c.data_reads == [80 * 12]
    again = sensor.read_fifo_batch()
    assert [item[0] for item in again.sets] == list(range(80, 100))
    assert sensor.read_fifo_batch().sets == []


def test_overrun_is_reported_without_reading_stale_data_and_reset_clears_it(tmp_path) -> None:
    sensor, i2c = _fifo_sensor(tmp_path)
    sensor.configure()
    i2c.push_sets([(1, 2, 3, 4, 5, 6)] * 10)
    i2c.overrun = True
    batch = sensor.read_fifo_batch()
    assert batch.overrun and batch.sets == [] and i2c.data_reads == []
    sensor.reset_fifo()
    assert not i2c.overrun and i2c.registers[FIFO_CTRL5] != 0


# ---- observer loop, settings endpoint, raw capture --------------------------------------


def _observer(tmp_path: Path, **overrides) -> observer.Observer:
    runtime = tmp_path / "runtime"
    instance = observer.Observer(
        api_url="http://unused.invalid",
        journal_path=tmp_path / "events.jsonl",
        runtime_dir=runtime,
        status_path=runtime / "status.json",
        bus_hz=400_000,
        **overrides,
    )
    instance._observe_window = lambda *_args: None
    instance._write_status = lambda _details: None
    return instance


class ScriptedFifoSensor:
    def __init__(self, instance: observer.Observer, settings: ImuRateSettings, batches) -> None:
        self.settings = settings
        self.instance = instance
        self.batches = list(batches)
        self.resets = 0

    def read_fifo_batch(self):
        if not self.batches:
            self.instance.stop_event.set()
            return type(self)._empty()
        return self.batches.pop(0)

    def reset_fifo(self) -> None:
        self.resets += 1

    @staticmethod
    def _empty():
        from imu_observer.i2c_driver import FifoBatch
        return FifoBatch([], time.monotonic(), 0.0, False, 0)


def _batch(count: int, *, overrun: bool = False, value: int = 100):
    from imu_observer.i2c_driver import FifoBatch
    return FifoBatch([(value, 0, 0, 0, 0, 16384)] * count, time.monotonic(), 0.001, overrun, 0)


def test_fifo_loop_reduces_full_rate_sets_to_the_52hz_stream(tmp_path) -> None:
    instance = _observer(tmp_path)
    settings = ImuRateSettings(odr_hz=1660, batch_ms=2)
    sensor = ScriptedFifoSensor(instance, settings, [_batch(8) for _ in range(16)])  # 128 sets
    subscriber = instance.sample_stream.subscribe()
    instance._sample_loop(sensor)
    received = [subscriber.get_nowait()[0] for _ in range(subscriber.qsize())]
    assert len(received) == 3  # 128 sets / 32 per block = 4 blocks; the first only primes the triangular window
    assert received[0]["gyro_dps"][0] == pytest.approx(100 * 0.00875)
    assert received[0]["accel_g"][2] == pytest.approx(16384 * FIFO_ACCEL_G_PER_LSB)
    assert instance.rate_status()["fifo"]["sets"] == 128


def test_fifo_overrun_resets_the_fifo_and_discards_a_partial_average(tmp_path) -> None:
    instance = _observer(tmp_path)
    sensor = ScriptedFifoSensor(
        instance, ImuRateSettings(odr_hz=104, batch_ms=2),
        [_batch(1), _batch(0, overrun=True), _batch(2), _batch(2)],
    )
    subscriber = instance.sample_stream.subscribe()
    instance._sample_loop(sensor)
    assert sensor.resets == 2  # one flush when the loop starts, one for the overrun
    assert instance.rate_status()["fifo"]["overruns"] == 1
    assert subscriber.qsize() == 1  # 4 sets after the reset = 2 blocks of 2: one output; the pre-overrun set was dropped


def test_reconfigure_request_ends_the_loop_for_a_clean_sensor_restart(tmp_path) -> None:
    instance = _observer(tmp_path)
    sensor = ScriptedFifoSensor(instance, ImuRateSettings(odr_hz=208), [_batch(4)] * 50)
    threading.Timer(0.05, instance.reconfigure_event.set).start()
    instance._sample_loop(sensor)
    assert not instance.stop_event.is_set() and sensor.batches


def test_raw_capture_writes_full_rate_sets_and_marks_gaps(tmp_path) -> None:
    instance = _observer(tmp_path)
    settings = ImuRateSettings(odr_hz=416, batch_ms=2)
    instance.rate_settings = settings
    sensor = ScriptedFifoSensor(instance, settings, [_batch(4, value=7)] * 5 + [_batch(0, overrun=True)] + [_batch(4, value=9)] * 5)
    assert instance.start_raw_capture({"seconds": 1})["state"] == "requested"
    instance._sample_loop(sensor)
    instance._finish_raw(state="complete", period=0.0024)
    status = instance.raw_capture_status()
    assert status["state"] == "complete" and status["sets"] == 40
    path = Path(status["path"])
    data, offset, values, gaps = path.read_bytes(), 0, [], 0
    while offset < len(data):
        _first, count, flags, _period = RAW_RECORD_HEADER.unpack_from(data, offset)
        offset += RAW_RECORD_HEADER.size
        values += [struct.unpack_from("<h", data, offset + 12 * index)[0] for index in range(count)]
        offset += 12 * count
        gaps += flags & 1
    assert len(values) == 40 and gaps == 2  # the open and the overrun
    assert set(values) == {7, 9}
    sidecar = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert sidecar["sets"] == 40 and sidecar["odr_hz"] == 416


def test_raw_capture_validates_requests(tmp_path) -> None:
    instance = _observer(tmp_path)
    for bad in ({"seconds": 0}, {"seconds": 61}, {"seconds": True}, {"s": 3}, [], {"seconds": 5, "x": 1}):
        with pytest.raises(ValueError):
            instance.start_raw_capture(bad)
    instance.start_raw_capture({"seconds": 5})
    with pytest.raises(PermissionError):
        instance.start_raw_capture({"seconds": 5})


@pytest.fixture
def control_server(tmp_path):
    instance = _observer(tmp_path)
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


def test_settings_endpoint_validates_persists_and_requests_a_sensor_restart(control_server) -> None:
    instance, base = control_server
    status, document = _call(f"{base}/settings")
    assert status == 200 and document["odr_hz"] == 1660 and 104 in document["supported_odr_hz"]
    status, document = _call(f"{base}/settings", {"odr_hz": 416})
    assert status == 200 and document["bus_occupancy_estimate"] < 0.55
    assert instance.reconfigure_event.is_set()
    assert json.loads(instance.settings_path.read_text(encoding="utf-8"))["odr_hz"] == 416
    assert _call(f"{base}/settings", {"odr_hz": 1000})[0] == 400
    assert _call(f"{base}/settings", {"odr_hz": 104, "extra": 1})[0] == 400
    assert instance.rate_settings.odr_hz == 416  # rejected requests changed nothing


def test_settings_endpoint_refuses_rates_the_bus_cannot_carry(control_server) -> None:
    instance, base = control_server
    instance.bus_hz = 100_000
    status, document = _call(f"{base}/settings", {"odr_hz": 833})
    assert status == 400 and "I2C bus" in document["message"]
    assert instance.rate_settings.odr_hz == 1660


def test_unchanged_settings_do_not_restart_the_sensor(control_server) -> None:
    instance, base = control_server
    assert _call(f"{base}/settings", {"odr_hz": 1660})[0] == 200
    assert not instance.reconfigure_event.is_set()


def test_a_lost_sensor_is_reported_unavailable_and_sampled_again_when_it_returns(tmp_path, monkeypatch) -> None:
    instance = _observer(tmp_path, stream_port=0)
    states: list[str] = []
    instance._write_status = lambda details: states.append(details["state"])
    instance.api.start = lambda: None
    instance.api.thread = threading.Thread(target=lambda: None)
    instance.api.thread.start()
    monkeypatch.setattr(instance.stop_event, "wait", lambda _timeout=None: instance.stop_event.is_set())
    attempts: list[int] = []

    class Bus:
        def close(self) -> None:
            pass

    def open_sensor(i2c, _runtime, settings):
        attempts.append(1)
        if len(attempts) == 1:
            raise OSError("sensor gone")
        sensor = ScriptedFifoSensor(instance, settings, [_batch(64)])
        sensor.i2c, sensor.identity = i2c, WHO_AM_I_LSM6DS3
        sensor.configure = sensor.restore = lambda: None
        sensor.target_configuration = dict
        return sensor

    monkeypatch.setattr(observer, "I2CDevice", Bus)
    monkeypatch.setattr(observer, "LSM6DS3", open_sensor)
    assert instance.run() == 0
    assert len(attempts) == 2
    assert states.index("unavailable") < states.index("warming_up") < states.index("stopped")
    assert instance.sensor_state == "stopped" and instance.last_sample_monotonic is not None
