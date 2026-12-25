from __future__ import annotations

import hashlib
import http.client
import importlib.util
import json
import struct
import sys
import threading
import time
import zlib
from datetime import datetime, timedelta, timezone
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

ROOT = Path(__file__).parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from gimbal_panel import Handler  # noqa: E402
from waiting import LONGER_THAN_A_STOP, join  # noqa: E402


_SPEC = importlib.util.spec_from_file_location("gimbal_tft_display_mirror_test", ROOT / "tools" / "gimbal_tft_display.py")
assert _SPEC is not None and _SPEC.loader is not None
display = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = display
_SPEC.loader.exec_module(display)


def _png_chunks(payload: bytes) -> list[tuple[bytes, bytes]]:
    assert payload.startswith(display.PNG_SIGNATURE)
    chunks = []
    offset = len(display.PNG_SIGNATURE)
    while offset < len(payload):
        length = struct.unpack(">I", payload[offset : offset + 4])[0]
        kind = payload[offset + 4 : offset + 8]
        data = payload[offset + 8 : offset + 8 + length]
        checksum = struct.unpack(">I", payload[offset + 8 + length : offset + 12 + length])[0]
        assert zlib.crc32(kind + data) & 0xFFFFFFFF == checksum
        chunks.append((kind, data))
        offset += length + 12
        if kind == b"IEND":
            break
    assert offset == len(payload)
    return chunks


def _write_pair(
    directory: Path,
    *,
    rendered_at: datetime | None = None,
    heartbeat_at: datetime | None = None,
    heartbeat_monotonic_ns: int | None = None,
) -> tuple[Path, Path, bytes]:
    status_path = directory / "status.json"
    frame_path = directory / "frame.png"
    rgb = bytes((12, 34, 56)) * (display.WIDTH * display.HEIGHT)
    frame_metadata = display.write_display_frame(frame_path, display.WIDTH, display.HEIGHT, rgb, 17)
    status = {
        "display": {
            "state": "rendered",
            "width": display.WIDTH,
            "height": display.HEIGHT,
            "render_count": 17,
            "mirror": {
                **frame_metadata,
                "rendered_at": (rendered_at or datetime.now().astimezone()).isoformat(),
                "heartbeat_at": (heartbeat_at or datetime.now().astimezone()).isoformat(),
                **(
                    {"heartbeat_monotonic_ns": heartbeat_monotonic_ns}
                    if heartbeat_monotonic_ns is not None
                    else {}
                ),
            },
        },
    }
    status_path.write_text(json.dumps(status), encoding="utf-8")
    return status_path, frame_path, frame_path.read_bytes()


def test_rgb_png_has_valid_dimensions_crc_and_lossless_rgb_data() -> None:
    rgb = bytes((1, 2, 3, 250, 128, 10))
    payload = display.encode_rgb_png(2, 1, rgb)
    chunks = _png_chunks(payload)

    assert [kind for kind, _data in chunks] == [b"IHDR", b"IDAT", b"IEND"]
    assert struct.unpack(">IIBBBBB", chunks[0][1]) == (2, 1, 8, 2, 0, 0, 0)
    assert zlib.decompress(chunks[1][1]) == b"\x00" + rgb


def test_rgb_png_rejects_mismatched_dimensions() -> None:
    with pytest.raises(ValueError, match="dimensions"):
        display.encode_rgb_png(2, 2, bytes(11))


def test_display_frame_is_published_atomically_with_digest_and_sequence(tmp_path: Path) -> None:
    frame_path = tmp_path / "run" / "frame.png"
    rgb = bytes((8, 9, 10)) * (display.WIDTH * display.HEIGHT)

    metadata = display.write_display_frame(frame_path, display.WIDTH, display.HEIGHT, rgb, 42)

    payload = frame_path.read_bytes()
    assert metadata["sequence"] == 42
    assert metadata["sha256"] == hashlib.sha256(payload).hexdigest()
    assert metadata["bytes"] == len(payload)
    assert metadata["rendered_at"]
    assert metadata["heartbeat_at"] == metadata["rendered_at"]
    assert isinstance(metadata["heartbeat_monotonic_ns"], int)
    assert not list(frame_path.parent.glob("*.tmp"))


def test_mirror_caps_preview_work_at_ten_hz_and_keeps_one_second_heartbeat() -> None:
    should_publish = display.should_publish_display_mirror

    assert should_publish(False, None, 1.0)
    assert not should_publish(True, 1.0, 1.05)
    assert not should_publish(True, 1.0, 1.099)
    assert should_publish(True, 1.0, 1.1)
    assert not should_publish(False, 1.1, 2.099)
    assert should_publish(False, 1.1, 2.1)


def test_unchanged_preview_refreshes_liveness_without_changing_image_identity() -> None:
    original = {
        "sequence": 17,
        "sha256": "a" * 64,
        "bytes": 123,
        "source": "renderer-output",
        "rendered_at": "2026-09-28T00:00:00+00:00",
        "heartbeat_at": "2026-09-28T00:00:00+00:00",
        "heartbeat_monotonic_ns": 10,
    }

    refreshed = display.refresh_display_frame_liveness(
        original,
        now=datetime(2026, 9, 28, 1, 2, 3, 456000, tzinfo=timezone.utc),
        now_monotonic_ns=20,
    )

    assert refreshed == {
        **original,
        "heartbeat_at": "2026-09-28T01:02:03.456+00:00",
        "heartbeat_monotonic_ns": 20,
    }
    assert refreshed["rendered_at"] == "2026-09-28T00:00:00+00:00"
    assert original["heartbeat_at"] == "2026-09-28T00:00:00+00:00"


def test_panel_mirror_reads_only_fresh_matching_frame(tmp_path: Path) -> None:
    status_path, frame_path, expected = _write_pair(tmp_path)

    image, metadata = __import__("gimbal_panel").load_display_mirror(status_path, frame_path)

    assert image == expected
    assert metadata["sequence"] == "17"
    assert metadata["source"] == "renderer-output"


def test_panel_retries_brief_atomic_frame_status_skew(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    status_path, frame_path, _old_frame = _write_pair(tmp_path)
    status = json.loads(status_path.read_text(encoding="utf-8"))
    new_rgb = bytes((90, 80, 70)) * (display.WIDTH * display.HEIGHT)
    new_mirror = display.write_display_frame(frame_path, display.WIDTH, display.HEIGHT, new_rgb, 18)
    status["display"]["mirror"].update(new_mirror)
    matching_status = json.dumps(status)
    sleep_calls: list[float] = []

    def finish_atomic_publish(delay: float) -> None:
        sleep_calls.append(delay)
        status_path.write_text(matching_status, encoding="utf-8")

    panel = sys.modules["gimbal_panel"]
    monkeypatch.setattr(panel.time, "sleep", finish_atomic_publish)

    image, metadata = panel.load_display_mirror(status_path, frame_path)

    assert image == frame_path.read_bytes()
    assert metadata["sequence"] == "18"
    assert sleep_calls == [panel.DISPLAY_MIRROR_RETRY_DELAY_SECONDS]


def test_panel_mirror_rejects_stale_or_mismatched_frame(tmp_path: Path) -> None:
    status_path, frame_path, _expected = _write_pair(
        tmp_path,
        rendered_at=datetime.now(timezone.utc) - timedelta(seconds=30),
        heartbeat_at=datetime.now(timezone.utc) - timedelta(seconds=30),
        heartbeat_monotonic_ns=time.monotonic_ns() - 30_000_000_000,
    )
    with pytest.raises(RuntimeError, match="螢幕影像"):
        __import__("gimbal_panel").load_display_mirror(status_path, frame_path)


def test_panel_accepts_fresh_renderer_after_wall_clock_steps_forward(tmp_path: Path) -> None:
    future = datetime.now(timezone.utc) + timedelta(hours=1)
    status_path, frame_path, expected = _write_pair(
        tmp_path,
        rendered_at=future,
        heartbeat_at=future,
    )

    image, _metadata = __import__("gimbal_panel").load_display_mirror(status_path, frame_path)

    assert image == expected


def test_panel_rejects_preview_with_unrecognized_source_metadata(tmp_path: Path) -> None:
    status_path, frame_path, _expected = _write_pair(tmp_path)
    status = json.loads(status_path.read_text(encoding="utf-8"))
    status["display"]["mirror"]["source"] = "framebuffer"
    status_path.write_text(json.dumps(status), encoding="utf-8")

    with pytest.raises(RuntimeError, match="螢幕影像"):
        __import__("gimbal_panel").load_display_mirror(status_path, frame_path)


def test_panel_mirror_rejects_png_dimensions_that_do_not_match_tft(tmp_path: Path) -> None:
    status_path, frame_path, _expected = _write_pair(tmp_path)
    wrong_frame = display.encode_rgb_png(1, 1, bytes((1, 2, 3)))
    frame_path.write_bytes(wrong_frame)
    status = json.loads(status_path.read_text(encoding="utf-8"))
    status["display"]["mirror"]["sha256"] = hashlib.sha256(wrong_frame).hexdigest()
    status_path.write_text(json.dumps(status), encoding="utf-8")

    with pytest.raises(RuntimeError, match="螢幕影像"):
        __import__("gimbal_panel").load_display_mirror(status_path, frame_path)


@pytest.fixture
def panel_server(tmp_path: Path):
    status_path, frame_path, expected = _write_pair(tmp_path)
    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.display_status_path = status_path
    server.display_frame_path = frame_path
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield server, expected, status_path
    finally:
        server.shutdown()
        server.server_close()
        join(thread)


def test_panel_serves_frame_with_cache_busting_and_runtime_headers(panel_server) -> None:
    server, expected, _status_path = panel_server
    with urlopen(f"http://127.0.0.1:{server.server_port}/api/display/frame") as response:
        assert response.status == 200
        assert response.headers["Content-Type"] == "image/png"
        assert response.headers["Cache-Control"] == "no-store, no-cache, must-revalidate"
        assert response.headers["X-Display-Sequence"] == "17"
        assert response.headers["X-Display-Source"] == "renderer-output"
        assert response.headers["X-Display-Rendered-At"]
        assert response.headers["X-Display-Heartbeat-At"]
        assert response.headers["ETag"] == f'"{hashlib.sha256(expected).hexdigest()}"'
        assert response.read() == expected


def test_panel_returns_not_modified_for_a_matching_frame_etag(panel_server) -> None:
    server, expected, _status_path = panel_server
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=LONGER_THAN_A_STOP)
    connection.request("GET", "/api/display/frame")
    first = connection.getresponse()
    etag = first.getheader("ETag")
    first.read()
    assert first.status == 200
    assert etag == f'"{hashlib.sha256(expected).hexdigest()}"'

    connection.request("GET", "/api/display/frame", headers={"If-None-Match": etag})
    unchanged = connection.getresponse()
    try:
        assert unchanged.status == 304
        assert unchanged.getheader("ETag") == etag
        assert unchanged.getheader("X-Display-Sequence") == "17"
        assert unchanged.getheader("X-Display-Source") == "renderer-output"
        assert unchanged.getheader("X-Display-Rendered-At")
        assert unchanged.getheader("X-Display-Heartbeat-At")
        assert unchanged.read() == b""
    finally:
        connection.close()


def test_panel_uses_weak_comparison_for_get_if_none_match(panel_server) -> None:
    server, expected, _status_path = panel_server
    etag = f'"{hashlib.sha256(expected).hexdigest()}"'
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=LONGER_THAN_A_STOP)

    connection.request("GET", "/api/display/frame", headers={"If-None-Match": f'"other", W/{etag}'})
    response = connection.getresponse()
    try:
        assert response.status == 304
        assert response.read() == b""
    finally:
        connection.close()


def test_panel_mirror_is_truthfully_labeled_and_module_is_present() -> None:
    display_card = (ROOT / "web" / "system" / "display-card.mjs").read_text(encoding="utf-8")

    assert "Pi 螢幕輸出" in display_card
    assert "alt: 'Pi TFT 顯示程式輸出的畫面預覽'" in display_card
    assert "螢幕本身不會回傳畫面" not in display_card
    assert "id: 'tft-mirror-state'" in display_card
    assert "id: 'tft-mirror-image'" in display_card
    assert (ROOT / "web" / "system" / "display-mirror.mjs").is_file()


def test_panel_refuses_to_serve_stale_framebuffer_snapshot(panel_server) -> None:
    server, _expected, status_path = panel_server
    payload = json.loads(status_path.read_text(encoding="utf-8"))
    payload["display"]["mirror"]["heartbeat_at"] = (
        datetime.now(timezone.utc) - timedelta(seconds=30)
    ).isoformat()
    payload["display"]["mirror"]["heartbeat_monotonic_ns"] = time.monotonic_ns() - 30_000_000_000
    status_path.write_text(json.dumps(payload), encoding="utf-8")

    with pytest.raises(HTTPError) as error:
        urlopen(f"http://127.0.0.1:{server.server_port}/api/display/frame")

    assert error.value.code == 503
    assert json.loads(error.value.read())["status"] == "unavailable"


def test_panel_rejects_unknown_methods_for_read_only_mirror(panel_server) -> None:
    server, _expected, _status_path = panel_server
    connection = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=LONGER_THAN_A_STOP)
    connection.request("POST", "/api/display/frame", body=b"{}", headers={"Content-Type": "application/json"})
    response = connection.getresponse()
    try:
        assert response.status == 405
        assert response.headers["Allow"] == "GET"
    finally:
        response.read()
        connection.close()


def test_panel_mirror_failures_carry_a_stable_reason_for_the_ui(tmp_path: Path) -> None:
    panel = __import__("gimbal_panel")
    stale_status, stale_frame, _expected = _write_pair(
        tmp_path / "stale",
        heartbeat_monotonic_ns=time.monotonic_ns() - 30_000_000_000,
    )
    with pytest.raises(panel.DisplayMirrorUnavailable) as stale:
        panel.load_display_mirror(stale_status, stale_frame)
    assert stale.value.reason == "stale"

    with pytest.raises(panel.DisplayMirrorUnavailable) as missing:
        panel.load_display_mirror(tmp_path / "missing.json", tmp_path / "missing.png")
    assert missing.value.reason == "not_ready"

    bad_status, bad_frame, _expected = _write_pair(tmp_path / "bad")
    payload = json.loads(bad_status.read_text(encoding="utf-8"))
    payload["display"]["mirror"]["source"] = "framebuffer"
    bad_status.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(panel.DisplayMirrorUnavailable) as invalid:
        panel.load_display_mirror(bad_status, bad_frame)
    assert invalid.value.reason == "invalid"

    skew_status, skew_frame, _expected = _write_pair(tmp_path / "skew")
    skew_frame.write_bytes(display.encode_rgb_png(display.WIDTH, display.HEIGHT, bytes(3) * (display.WIDTH * display.HEIGHT)))
    with pytest.raises(panel.DisplayMirrorUnavailable) as skew:
        panel.load_display_mirror(skew_status, skew_frame)
    assert skew.value.reason == "syncing"


def test_panel_http_failure_body_names_the_reason(panel_server) -> None:
    server, _expected, status_path = panel_server
    payload = json.loads(status_path.read_text(encoding="utf-8"))
    payload["display"]["mirror"]["heartbeat_monotonic_ns"] = time.monotonic_ns() - 30_000_000_000
    status_path.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(HTTPError) as error:
        urlopen(f"http://127.0.0.1:{server.server_port}/api/display/frame")
    assert error.value.code == 503
    body = json.loads(error.value.read())
    error.value.close()
    assert body["reason"] == "stale"
    assert error.value.headers["Cache-Control"] == "no-store"


def test_panel_never_answers_not_modified_for_a_stale_frame(panel_server) -> None:
    server, expected, status_path = panel_server
    etag = f'"{hashlib.sha256(expected).hexdigest()}"'
    payload = json.loads(status_path.read_text(encoding="utf-8"))
    payload["display"]["mirror"]["heartbeat_monotonic_ns"] = time.monotonic_ns() - 30_000_000_000
    status_path.write_text(json.dumps(payload), encoding="utf-8")
    request = Request(f"http://127.0.0.1:{server.server_port}/api/display/frame", headers={"If-None-Match": etag})
    with pytest.raises(HTTPError) as error:
        urlopen(request)
    error.value.close()
    assert error.value.code == 503
