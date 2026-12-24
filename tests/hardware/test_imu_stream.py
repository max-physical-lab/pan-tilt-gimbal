from __future__ import annotations

import http.client
import json
import threading
import time

import pytest

from gimbalctl.hardware.imu import ImuSample
from gimbalctl.hardware.imu_stream import ImuSampleBroadcaster, StreamUnavailable, create_imu_stream_server
from waiting import LONGER_THAN_A_STOP, join


def _sample(timestamp: float) -> ImuSample:
    return ImuSample(
        monotonic=timestamp,
        gyro_dps=(1.0, -2.0, 3.0),
        accel_g=(0.1, 0.2, 0.97),
        gyro_monotonic=timestamp,
        accel_monotonic=timestamp,
    )


def test_broadcaster_reports_observed_rate_and_preserves_each_sensor_sample() -> None:
    stream = ImuSampleBroadcaster(source_id="sensor-boot", queue_size=64)
    subscriber = stream.subscribe()

    for index in range(52):
        stream.publish(_sample(index / 52), timestamp_ms=1_000 + index * 1000 / 52)

    first, _ = subscriber.get_nowait()
    last = None
    for _ in range(51):
        last, _ = subscriber.get_nowait()
    assert first["sequence"] == 1
    assert last is not None
    assert last["sequence"] == 52
    assert last["gyro_dps"] == [1.0, -2.0, 3.0]
    assert last["accel_g"] == [0.1, 0.2, 0.97]
    assert last["observed_rate_hz"] == 52.0
    assert last["gyro_rate_hz"] == 52.0
    assert last["accel_rate_hz"] == 52.0
    assert stream.snapshot()["sample_count"] == 52
    stream.unsubscribe(subscriber)


def test_channel_rates_remain_52hz_when_data_ready_events_are_staggered() -> None:
    stream = ImuSampleBroadcaster(source_id="sensor-boot")
    subscriber = stream.subscribe()

    for index in range(52):
        gyro_time = index / 52
        stream.publish(
            ImuSample(
                monotonic=gyro_time,
                gyro_dps=(1.0, 2.0, 3.0),
                accel_g=None,
                gyro_monotonic=gyro_time,
                accel_monotonic=None,
            ),
            timestamp_ms=1_000 + gyro_time * 1000,
        )
        accel_time = gyro_time + 1 / 104
        stream.publish(
            ImuSample(
                monotonic=accel_time,
                gyro_dps=None,
                accel_g=(0.0, 0.0, 1.0),
                gyro_monotonic=None,
                accel_monotonic=accel_time,
            ),
            timestamp_ms=1_000 + accel_time * 1000,
        )

    payload = None
    for _ in range(104):
        payload, _ = subscriber.get_nowait()
    assert payload is not None
    assert 100 <= payload["observed_rate_hz"] <= 106
    assert payload["gyro_rate_hz"] == 52.0
    assert payload["accel_rate_hz"] == 52.0
    stream.unsubscribe(subscriber)


def test_missing_sample_estimate_is_per_channel_and_health_visible() -> None:
    stream = ImuSampleBroadcaster(source_id="sensor-boot")
    subscriber = stream.subscribe()
    for index in (0, 1, 3, 6):
        timestamp = index / 52
        stream.publish(_sample(timestamp), timestamp_ms=1_000 + timestamp * 1000)
    payload = None
    while not subscriber.empty():
        payload, _ = subscriber.get_nowait()
    assert payload is not None
    assert payload["gyro_gap_estimate"] == 3
    assert payload["accel_gap_estimate"] == 3
    health = stream.snapshot()
    assert health["gyro_gap_estimate"] == 3
    assert health["accel_gap_estimate"] == 3
    stream.unsubscribe(subscriber)


def test_slow_subscriber_drops_oldest_samples_without_blocking_publisher() -> None:
    stream = ImuSampleBroadcaster(source_id="sensor-boot", queue_size=2)
    subscriber = stream.subscribe()

    for index in range(4):
        stream.publish(_sample(index / 52), timestamp_ms=1_000 + index)

    first, first_dropped = subscriber.get_nowait()
    last, last_dropped = subscriber.get_nowait()
    assert [first["sequence"], last["sequence"]] == [3, 4]
    assert first_dropped == 1
    assert last_dropped == 2
    stream.unsubscribe(subscriber)


def test_subscriber_limit_is_enforced_and_released() -> None:
    stream = ImuSampleBroadcaster(max_subscribers=1)
    first = stream.subscribe()
    with pytest.raises(StreamUnavailable, match="subscriber_limit_reached"):
        stream.subscribe()
    stream.unsubscribe(first)
    stream.subscribe()


def test_http_sse_endpoint_streams_samples_and_exposes_read_only_health() -> None:
    stream = ImuSampleBroadcaster(source_id="test-source")
    server = create_imu_stream_server(stream, host="127.0.0.1", port=0)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    host, port = server.server_address
    try:
        health_connection = http.client.HTTPConnection(host, port, timeout=LONGER_THAN_A_STOP)
        health_connection.request("GET", "/healthz")
        health_response = health_connection.getresponse()
        health = json.loads(health_response.read())
        health_connection.close()
        assert health_response.status == 200
        assert health["source_id"] == "test-source"

        connection = http.client.HTTPConnection(host, port, timeout=LONGER_THAN_A_STOP)
        connection.request("GET", "/stream")
        response = connection.getresponse()
        assert response.status == 200
        assert response.getheader("Content-Type").startswith("text/event-stream")
        assert response.readline() == b": connected\n"
        assert response.readline() == b"\n"

        stream.publish(_sample(1.0), timestamp_ms=1_700_000_000_000)
        assert response.readline().startswith(b"id: test-source:1\n")
        data_line = response.readline()
        assert data_line.startswith(b"data: ")
        event = json.loads(data_line.removeprefix(b"data: "))
        assert event["sequence"] == 1
        assert event["timestamp_ms"] == 1_700_000_000_000
        assert event["gyro_dps"] == [1.0, -2.0, 3.0]
        assert event["dropped_before"] == 0
        assert response.readline() == b"\n"
        connection.close()
    finally:
        server.shutdown()
        server.server_close()
        join(thread)
        time.sleep(0.02)


def test_a_declared_restart_does_not_count_as_lost_samples() -> None:
    from gimbalctl.hardware.imu import ImuSample
    from gimbalctl.hardware.imu_stream import ImuSampleBroadcaster

    broadcaster = ImuSampleBroadcaster()
    sample = lambda t: ImuSample(monotonic=t, gyro_dps=(0, 0, 0), accel_g=(0, 0, 1), gyro_monotonic=t, accel_monotonic=t)  # noqa: E731
    broadcaster.publish(sample(1.0))
    broadcaster.publish(sample(1.5))  # a real half-second hole
    assert broadcaster.snapshot()["gyro_gap_estimate"] > 0
    counted = broadcaster.snapshot()["gyro_gap_estimate"]
    broadcaster.note_discontinuity()
    broadcaster.publish(sample(3.0))  # after a deliberate restart
    assert broadcaster.snapshot()["gyro_gap_estimate"] == counted
