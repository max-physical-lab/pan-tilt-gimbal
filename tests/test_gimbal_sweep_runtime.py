from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import pytest

from gimbalctl.gimbal_sweep_runtime import SineSweepRuntime, SweepRuntimeError


def _runtime(
    tmp_path: Path,
    *,
    state: dict[str, object] | None = None,
    set_active=None,
) -> tuple[SineSweepRuntime, list[tuple[str, int, int]], list[str | None]]:
    status = state or {
        "motor_power_enabled": True,
        "imu_state": "sampling_52hz",
        "imu_sample_age_seconds": 0.01,
        "health_age_seconds": 1.0,
        "undervoltage_now": False,
        "throttled_now": False,
        "temperature_c": 48.0,
        "pan_online": False,
        "pan_can_enabled": False,
        "pan_speed_rpm": 0,
        "pan_zero_relative_platform_degrees": 0.0,
    }
    sent: list[tuple[str, int, int]] = []
    active: list[str | None] = []

    def owner(session_id: str | None) -> None:
        active.append(session_id)
        if set_active is not None:
            set_active(session_id)

    runtime = SineSweepRuntime(
        experiment_root=tmp_path / "experiments",
        preflight=lambda: dict(status),
        monitor=lambda: dict(status),
        read_encoder=lambda _session_id: pytest.fail("preflight failure must not read encoder"),
        send_speed=lambda session_id, rpm, accel: sent.append((session_id, rpm, accel)) or {},
        renew_lease=lambda _session_id, _speed: None,
        set_active=owner,
        imu_capture=lambda *_args: pytest.fail("preflight failure must not start IMU capture"),
    )
    return runtime, sent, active


def test_runtime_archives_preflight_failure_without_sending_motor_commands(tmp_path: Path) -> None:
    runtime, sent, active = _runtime(tmp_path)

    started = runtime.start(20260927)
    assert started["state"] == "preflight"
    assert runtime._thread is not None
    runtime._thread.join(timeout=3.0)
    assert not runtime._thread.is_alive()

    final = runtime.snapshot()
    assert final["state"] == "failed"
    assert "Pan CAN ID 1" in str(final["error"])
    assert len(active) == 2 and active[0] is not None and active[1] is None
    assert sent == []

    session_dir = Path(str(final["session_path"]))
    archive = json.loads((session_dir / "session-final.json").read_text())
    assert archive["state"] == "failed"
    assert archive["completed_runs"] == 0
    assert archive["finished_runs"] == archive["valid_runs"] == archive["failed_runs"] == 0
    assert archive["cancelled_runs"] == 0
    sums = (session_dir / "SHA256SUMS").read_text()
    assert "events.jsonl" in sums
    manifest = (session_dir / "manifest.sha256").read_text().split()[0]
    assert manifest == hashlib.sha256((session_dir / "session-final.json").read_bytes()).hexdigest()


def test_runtime_exception_is_counted_and_archived_as_failed_run(tmp_path: Path) -> None:
    runtime, _sent, _active = _runtime(tmp_path)
    session_dir = tmp_path / "session"
    session_dir.mkdir()
    session_id = "d303d32a-48d9-4d81-a8db-a394942e5a50"
    run_id = "5e4ad724-1193-4829-b48b-61db0c248792"
    runtime._session_dir = session_dir
    runtime._session_id = session_id
    runtime._seed = 7
    runtime._planned_count = 1
    runtime._check_preflight = lambda **_kwargs: {"motor_power_enabled": True}
    runtime._calibrate_sensor_axis = lambda *_args: {}
    def fail_after_partial_capture(**kwargs: object) -> None:
        run_dir = Path(str(kwargs["session_dir"])) / "runs" / f"001-{run_id}"
        run_dir.mkdir(parents=True)
        (run_dir / "run.json").write_text('{"partial":true}\n', encoding="utf-8")
        (run_dir / "commands.jsonl").write_text(
            '{"status":"tty_write_complete","write_done_monotonic_ns":1000000000,"deadline_lateness_ms":2}\n'
            '{"status":"tty_write_complete","write_done_monotonic_ns":1020000000,"deadline_lateness_ms":3}\n'
            '{"status":"deadline_missed_no_send"}\n'
            '{"status":"write_failed"}\n',
            encoding="utf-8",
        )
        (run_dir / "encoder.jsonl").write_text('{"coordinate_counts":123}\n', encoding="utf-8")
        (run_dir / "imu.jsonl").write_text('{"gyro_dps":[0,0,0]}\n', encoding="utf-8")
        with (run_dir / "imu.jsonl").open("ab") as imu:
            imu.write(b"\xff\n")
        raise OSError("simulated CAN write failure")

    runtime._run_cell = fail_after_partial_capture
    runtime._try_emergency_stop = lambda *_args: {
        "confirmed": True,
        "gpio17_changed": False,
        "attempts": 1,
    }

    row = {
        "index": 1,
        "run_id": run_id,
        "amplitude_deg": 5.0,
        "omega_rad_s": 0.5,
        "update_rate_hz": 50,
        "repeat": 1,
    }
    runtime._run_session([row])

    final = runtime.snapshot()
    assert final["state"] == "failed"
    assert final["finished_runs"] == final["failed_runs"] == 1
    summary_path = session_dir / "runs" / f"001-{run_id}" / "summary.json"
    summary = json.loads(summary_path.read_text())
    assert summary["outcome"] == "failed"
    assert "simulated CAN write failure" in summary["error"]
    assert summary["stop"]["confirmed"] is True
    assert summary["tty_write_success_count"] is None
    assert summary["missed_deadline_slot_count"] is None
    assert summary["failed_write_count"] is None
    assert summary["late_by_at_least_one_period_count"] is None
    assert summary["achieved_tty_write_rate_hz"] is None
    assert summary["encoder_sample_count"] is None
    assert summary["imu_sample_count"] is None
    assert summary["partial_observations"]["tty_write_success_count"] == 2
    assert summary["partial_observations"]["missed_deadline_slot_count"] == 1
    assert summary["partial_observations"]["failed_write_count"] == 1
    assert summary["partial_observations"]["encoder_sample_count"] == 1
    assert summary["partial_observations"]["imu_sample_count"] == 1
    assert summary["partial_observations"]["commands_log_state"] == "closure_unverified"
    assert summary["partial_observations"]["commands_log_closure_verified"] is False
    assert summary["partial_observations"]["tty_write_rate_hz"] is None
    assert set(summary["data_files"]) == {"run", "commands", "encoder", "imu"}
    assert summary["data_files"]["imu"]["malformed_line_count"] == 1
    for artifact in summary["data_files"].values():
        artifact_path = Path(artifact["path"])
        assert artifact["bytes"] == artifact_path.stat().st_size
        assert artifact["sha256"] == hashlib.sha256(artifact_path.read_bytes()).hexdigest()
    archive = json.loads((session_dir / "session-final.json").read_text())
    assert archive["finished_runs"] == archive["failed_runs"] == 1
    assert archive["state"] == "failed"


def test_failed_run_marks_incomplete_derived_timing_metrics_unknown(tmp_path: Path) -> None:
    runtime, _sent, _active = _runtime(tmp_path)
    session_dir = tmp_path / "session"
    session_dir.mkdir()
    row = {
        "index": 1,
        "run_id": "5e4ad724-1193-4829-b48b-61db0c248792",
        "amplitude_deg": 5.0,
        "omega_rad_s": 0.5,
        "update_rate_hz": 50,
        "repeat": 1,
    }
    run_dir = session_dir / "runs" / f"001-{row['run_id']}"
    run_dir.mkdir(parents=True)
    (run_dir / "commands.jsonl").write_text(
        '{"status":"tty_write_complete","write_done_monotonic_ns":1000000000,"deadline_lateness_ms":2}\n'
        '{"status":"tty_write_complete"}\n',
        encoding="utf-8",
    )

    summary = runtime._record_failed_run(
        session_dir=session_dir,
        session_id="d303d32a-48d9-4d81-a8db-a394942e5a50",
        row=row,
        error="truncated command evidence",
        stop_result=None,
    )

    assert summary["tty_write_success_count"] is None
    assert summary["achieved_tty_write_rate_hz"] is None
    assert summary["late_by_at_least_one_period_count"] is None
    assert summary["deadline_lateness_ms"] == {"p50": None, "p95": None, "p99": None, "max": None}
    assert summary["tty_write_interval_ms"] == {"p50": None, "p95": None, "p99": None, "max": None}
    assert summary["partial_observations"]["tty_write_success_count"] == 2
    assert summary["partial_observations"]["tty_write_rate_hz"] is None


def test_failed_run_invalid_command_object_disables_derived_metrics(tmp_path: Path) -> None:
    runtime, _sent, _active = _runtime(tmp_path)
    session_dir = tmp_path / "session"
    session_dir.mkdir()
    row = {
        "index": 1,
        "run_id": "5e4ad724-1193-4829-b48b-61db0c248792",
        "amplitude_deg": 5.0,
        "omega_rad_s": 0.5,
        "update_rate_hz": 50,
        "repeat": 1,
    }
    run_dir = session_dir / "runs" / f"001-{row['run_id']}"
    run_dir.mkdir(parents=True)
    (run_dir / "commands.jsonl").write_text(
        '{"status":"tty_write_complete","write_done_monotonic_ns":1000000000,"deadline_lateness_ms":2}\n'
        '{"status":"tty_write_complete","write_done_monotonic_ns":1020000000,"deadline_lateness_ms":3}\n'
        '{"write_done_monotonic_ns":1040000000,"deadline_lateness_ms":1}\n'
        '{"status":"future_status","write_done_monotonic_ns":1060000000,"deadline_lateness_ms":1}\n'
        '{"status":[],"write_done_monotonic_ns":1080000000,"deadline_lateness_ms":1}\n'
        '{"status":{},"write_done_monotonic_ns":1100000000,"deadline_lateness_ms":1}\n'
        '{"status":null,"write_done_monotonic_ns":1120000000,"deadline_lateness_ms":1}\n'
        '{"status":7,"write_done_monotonic_ns":1140000000,"deadline_lateness_ms":1}\n'
        '{"status":true,"write_done_monotonic_ns":1160000000,"deadline_lateness_ms":1}\n',
        encoding="utf-8",
    )

    summary = runtime._record_failed_run(
        session_dir=session_dir,
        session_id="d303d32a-48d9-4d81-a8db-a394942e5a50",
        row=row,
        error="invalid command evidence",
        stop_result=None,
    )

    assert summary["partial_observations"]["commands_log_state"] == "invalid"
    assert summary["partial_observations"]["commands_invalid_record_count"] == 7
    assert summary["partial_observations"]["tty_write_success_count"] == 2
    assert summary["partial_observations"]["tty_write_rate_hz"] is None
    assert summary["partial_observations"]["deadline_lateness_ms"] == {
        "p50": None, "p95": None, "p99": None, "max": None
    }
    assert summary["tty_write_interval_ms"] == {
        "p50": None, "p95": None, "p99": None, "max": None
    }


def test_failed_run_distinguishes_missing_artifacts_from_empty_samples(tmp_path: Path) -> None:
    runtime, _sent, _active = _runtime(tmp_path)
    session_dir = tmp_path / "session"
    row = {
        "index": 1,
        "run_id": "5e4ad724-1193-4829-b48b-61db0c248792",
        "amplitude_deg": 5.0,
        "omega_rad_s": 0.5,
        "update_rate_hz": 50,
        "repeat": 1,
    }
    run_dir = session_dir / "runs" / f"001-{row['run_id']}"
    run_dir.mkdir(parents=True)
    (run_dir / "encoder.jsonl").write_bytes(b"")

    summary = runtime._record_failed_run(
        session_dir=session_dir,
        session_id="d303d32a-48d9-4d81-a8db-a394942e5a50",
        row=row,
        error="preflight failure",
        stop_result=None,
    )

    observed = summary["partial_observations"]
    assert observed["commands_log_state"] == "missing"
    assert observed["tty_write_success_count"] is None
    assert observed["missed_deadline_slot_count"] is None
    assert observed["failed_write_count"] is None
    assert observed["encoder_sample_count"] == 0
    assert observed["imu_sample_count"] is None
    assert observed["tty_write_rate_hz"] is None


def test_runtime_seals_failed_start_if_control_lease_cannot_be_claimed(tmp_path: Path) -> None:
    def reject_owner(session_id: str | None) -> None:
        if session_id is not None:
            raise SweepRuntimeError("another controller owns Pan")

    runtime, sent, active = _runtime(tmp_path, set_active=reject_owner)

    with pytest.raises(SweepRuntimeError, match="another controller owns Pan"):
        runtime.start(7)

    final = runtime.snapshot()
    assert final["state"] == "failed"
    assert "another controller owns Pan" in str(final["error"])
    assert active and active[0] is not None
    assert sent == []
    session_dir = Path(str(final["session_path"]))
    assert (session_dir / "session-final.json").exists()
    assert (session_dir / "manifest.sha256").exists()


def test_event_journal_failure_does_not_skip_final_archive_or_final_state(tmp_path: Path) -> None:
    runtime, sent, _active = _runtime(tmp_path)
    append_event = runtime._append_event

    def fail_state_event(event: str, details: dict[str, object]) -> None:
        if event == "state_changed":
            raise OSError("simulated event disk failure")
        append_event(event, details)

    runtime._append_event = fail_state_event
    started = runtime.start(11)
    assert runtime._thread is not None
    runtime._thread.join(timeout=3.0)
    assert not runtime._thread.is_alive()

    final = runtime.snapshot()
    assert started["state"] == "preflight"
    assert final["state"] == "failed"
    assert "simulated event disk failure" in str(final["error"])
    assert sent == []
    session_dir = Path(str(final["session_path"]))
    archive = json.loads((session_dir / "session-final.json").read_text())
    assert archive["state"] == "failed"
    assert (session_dir / "SHA256SUMS").is_file()
    assert (session_dir / "manifest.sha256").is_file()


def test_lease_clear_failure_is_visible_and_marks_session_failed(tmp_path: Path) -> None:
    runtime, sent, _active = _runtime(tmp_path)
    renew_lease = runtime.renew_lease

    def fail_clear(session_id: str, speed: int | None) -> None:
        if speed is None:
            raise OSError("simulated lease backend failure")
        renew_lease(session_id, speed)

    runtime.renew_lease = fail_clear
    runtime.start(12)
    assert runtime._thread is not None
    runtime._thread.join(timeout=3.0)
    assert not runtime._thread.is_alive()

    final = runtime.snapshot()
    assert final["state"] == "failed"
    assert "lease clear failed" in str(final["error"])
    session_dir = Path(str(final["session_path"]))
    archive = json.loads((session_dir / "session-final.json").read_text())
    assert "lease clear failed" in archive["error"]
    assert sent == []


def test_unconfirmed_imu_capture_start_attempts_to_close_possible_partial_capture(tmp_path: Path) -> None:
    runtime, _sent, _active = _runtime(tmp_path)
    calls: list[str] = []

    def capture(action: str, run_id: str, _session_id: str, _metadata: dict[str, object]) -> dict[str, str]:
        calls.append(action)
        if action == "start":
            return {"state": "request_failed", "run_id": run_id}
        return {"state": "error", "run_id": run_id}

    runtime.imu_capture = capture

    with pytest.raises(SweepRuntimeError, match="IMU capture start was not confirmed"):
        runtime._capture("start", "run-1", "session-1", {})

    assert calls == ["start", "stop"]


@pytest.mark.parametrize(
    "field,value",
    [
        ("imu_sample_age_seconds", math.nan),
        ("imu_sample_age_seconds", True),
        ("health_age_seconds", math.inf),
        ("health_age_seconds", -0.01),
        ("temperature_c", math.nan),
        ("temperature_c", True),
    ],
)
def test_runtime_rejects_invalid_health_numbers(tmp_path: Path, field: str, value: object) -> None:
    runtime, _sent, _active = _runtime(tmp_path)
    healthy = {
        "motor_power_enabled": True,
        "imu_state": "sampling_52hz",
        "imu_sample_age_seconds": 0.01,
        "health_age_seconds": 1.0,
        "undervoltage_now": False,
        "throttled_now": False,
        "temperature_c": 48.0,
    }
    healthy[field] = value

    with pytest.raises(SweepRuntimeError):
        runtime._check_health(healthy)


def test_runtime_allows_one_stale_imu_check_but_fails_on_second_and_resets(tmp_path: Path) -> None:
    runtime, _sent, _active = _runtime(tmp_path)
    runtime._consecutive_stale_imu_checks = 0
    healthy = {
        "motor_power_enabled": True,
        "imu_state": "sampling_52hz",
        "imu_sample_age_seconds": 0.2,
        "health_age_seconds": 1.0,
        "undervoltage_now": False,
        "throttled_now": False,
        "temperature_c": 48.0,
    }

    assert runtime._check_runtime_health(healthy) is False
    with pytest.raises(SweepRuntimeError, match="two consecutive health checks"):
        runtime._check_runtime_health(healthy)
    assert runtime._consecutive_stale_imu_checks == 2

    healthy["imu_sample_age_seconds"] = 0.01
    assert runtime._check_runtime_health(healthy) is True
    assert runtime._consecutive_stale_imu_checks == 0


def test_pilot_speed_lease_is_renewed_throughout_pulse(tmp_path: Path, monkeypatch) -> None:
    import gimbalctl.gimbal_sweep_runtime as sweep_runtime

    runtime, sent, _active = _runtime(tmp_path)
    renewals: list[int | None] = []
    runtime.renew_lease = lambda _session, speed: renewals.append(speed)
    monkeypatch.setattr(sweep_runtime, "PILOT_LEASE_RENEW_INTERVAL_SECONDS", 0.01)

    runtime._hold_pilot_speed("session-test", 0.055)

    assert sent == [("session-test", 2, sweep_runtime.F6_ACCELERATION)]
    assert len(renewals) >= 4
    assert set(renewals) == {2}
