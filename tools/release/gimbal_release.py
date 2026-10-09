#!/usr/bin/env python3
"""Plan and gate manifest-bound Pan-Tilt Gimbal releases."""

from __future__ import annotations

import argparse
import ast
from datetime import datetime, timedelta, timezone
import fcntl
import hashlib
import inspect
import itertools
import json
import os
from pathlib import Path, PurePosixPath
import re
import stat
import subprocess
import sys
import tempfile
import tomllib
from typing import Any, Callable

if __package__:
    from . import status as gimbal_release_status
    from .retired_paths import RETIRED_PATH_COMPONENTS
else:
    import status as gimbal_release_status
    from retired_paths import RETIRED_PATH_COMPONENTS


REPOSITORY_NAME = "pan-tilt-gimbal"
MANIFEST_SCHEMA = "pan-tilt-gimbal.release-manifest.v1"
PREFLIGHT_SCHEMA = "pan-tilt-gimbal.release-preflight.v1"
RECEIPT_SCHEMA = "pan-tilt-gimbal.release-receipt.v1"
APPROVED_MIGRATION_COMMIT = "0da4b072d5a98b4a03a8f68528c6bd3863cfd8a7"
APPROVED_MIGRATION_DEPLOYER_SHA256 = "09abbb240d6fd93d0f255e38b6dd98a6d91fc8ccd63e33ff681230d6e13f0cf4"
LYRA_HOST = "Lyra"
LYRA_TARGET = "chenliangyu@100.99.30.38"
MIGRATION_DEPLOYER = "deploy/installers/migrate-legacy-tft.sh"
TFT_OPERATION_LOCK = "/run/lock/pan-tilt-gimbal-tft-operation.lock"
TAILNET_PANEL_DEPLOYER = "deploy/installers/deploy-gimbal-tailnet-panel.sh"
APPROVED_TAILNET_PANEL_DEPLOYER_SHA256 = "0183189412f7af6dca422e032f64df24bf07a5b1d947d4877c0b2e00a9168f09"
FAN_CONTROL_DEPLOYER = "deploy/installers/deploy-gimbal-fan-api.sh"
FAN_CONTROL_ENGINE = "tools/release/deploy_fan_api.py"
APPROVED_FAN_CONTROL_DEPLOYER_SHA256 = "8aa261e1833fbde5da17dd22fe54e2a3527a0ec67ce73f3b4737e319d9a21f47"
APPROVED_FAN_CONTROL_ENGINE_SHA256 = "7f74ea09c45253dfe74d1e9e7ff2d8cc0e2676c698324c0352ba671800610be6"
FAN_CONTROL_ARTIFACTS = (
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/hardware/__init__.py",
    "src/gimbalctl/service/__init__.py",
    "src/gimbalctl/hardware/cooling_api.py",
    "src/gimbalctl/hardware/fan.py",
    "src/gimbalctl/hardware/fan_constants.py",
    "src/gimbalctl/hardware/fan_outputs.py",
    "src/gimbalctl/hardware/fan_sensors.py",
    "src/gimbalctl/hardware/fan_pins.py",
    "src/gimbalctl/hardware/gpio.py",
    "src/gimbalctl/service/release_identity.py",
    "tools/gimbal_fan_api.py",
    "tools/gimbal_fan_failsafe.py",
    FAN_CONTROL_ENGINE,
    "deploy/units/pan-tilt-gimbal-fan-api.service",
    "deploy/config/gimbal-nidec-pwm-overlay.dts",
    "deploy/config/fan-pins.json",
)
APPROVED_TFT_STATUS_DEPLOYER_SHA256 = "bb9cf47d8b9728fda65d2c34531dadde4e5a649615a31b72d8806b016ab2d3fc"
IMU_OBSERVER_DEPLOYER = "deploy/installers/deploy-gimbal-imu-observer-release.sh"
APPROVED_IMU_OBSERVER_DEPLOYER_SHA256 = "d482eb7017396bf4df1d629b4cccbf1aeddcf5b68f92fc178d83d88169d88dd5"
CAMERA_STREAM_DEPLOYER = "deploy/installers/deploy-gimbal-camera-stream-release.sh"
APPROVED_CAMERA_STREAM_DEPLOYER_SHA256 = "f7aeafde82b0cd14ab3b80eaf6a76529b624f82545365b3c24dcd07132bfa6e8"
CAMERA_STREAM_ENGINE = "tools/release/deploy_camera_stream.py"
APPROVED_CAMERA_STREAM_ENGINE_SHA256 = "5f4ee03c34dfa4aac946d7aabb3acafc88bf9dcce49d858b1b3ba6eaa702bf26"
CONTROL_RUNTIME_DEPLOYER = "deploy/installers/deploy-gimbal-control-runtime-release.sh"
APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256 = "b5b537d5b3aabde5f15ae0c15a74f8dd38ab96d33c8977c5c6c713f4db5a3a19"
CONTROL_RUNTIME_ENGINE = "tools/release/deploy_control_runtime.py"
APPROVED_CONTROL_RUNTIME_ENGINE_SHA256 = "af39a4f00018019adb572107b63de110608c8c6fdf040181bcd8bebb05ed4cbf"
FAILED_APPLY_OMITTED_CONTROL_ARTIFACT = "src/gimbalctl/phase1_study_tref_search.py"
FAILED_APPLY_MANIFEST_SHA256 = "9bfdbbc51913968a3804b7fbf1c168144994c00229edfae5d979c523704f1d48"
FAILED_APPLY_SOURCE_COMMIT = "6d29e955f03cc0c1d0e43d880aff0b43c9d90433"
CONTROL_RUNTIME_ARTIFACTS = (
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/can/__init__.py",
    "src/gimbalctl/encoder/__init__.py",
    "src/gimbalctl/hardware/__init__.py",
    "src/gimbalctl/motion/__init__.py",
    "src/gimbalctl/motion/studies/__init__.py",
    "src/gimbalctl/phase1/__init__.py",
    "src/gimbalctl/phase1/archive/__init__.py",
    "src/gimbalctl/phase1/candidate/__init__.py",
    "src/gimbalctl/phase1/encoder/__init__.py",
    "src/gimbalctl/phase1/evidence/__init__.py",
    "src/gimbalctl/phase1/rate/__init__.py",
    "src/gimbalctl/service/__init__.py",
    "src/gimbalctl/sweep/__init__.py",
    "tools/control_runtime/__init__.py",
    "tools/phase1_api/__init__.py",
    "src/gimbalctl/motion/axis_calibration.py",
    "src/gimbalctl/motion/speed_units.py",
    "src/gimbalctl/can/owner_runtime.py",
    "src/gimbalctl/can/rx_dispatcher.py",
    "src/gimbalctl/can/tx_scheduler.py",
    "src/gimbalctl/encoder/feedback.py",
    "src/gimbalctl/encoder/feedback_models.py",
    "src/gimbalctl/encoder/feedback_polling.py",
    "src/gimbalctl/encoder/feedback_auto_return.py",
    "src/gimbalctl/encoder/velocity.py",
    "src/gimbalctl/can/bus.py",
    "src/gimbalctl/can/errors.py",
    "src/gimbalctl/can/clock.py",
    "src/gimbalctl/can/frames.py",
    "src/gimbalctl/can/codec.py",
    "src/gimbalctl/can/bus_io.py",
    "src/gimbalctl/can/bus_readers.py",
    "src/gimbalctl/can/bus_commands.py",
    "src/gimbalctl/sweep/analysis.py",
    "src/gimbalctl/sweep/runtime.py",
    "src/gimbalctl/sweep/runtime_limits.py",
    "src/gimbalctl/sweep/runtime_records.py",
    "src/gimbalctl/sweep/runtime_signal.py",
    "src/gimbalctl/sweep/runtime_health.py",
    "src/gimbalctl/sweep/runtime_motion.py",
    "src/gimbalctl/sweep/runtime_setup.py",
    "src/gimbalctl/sweep/runtime_cells.py",
    "src/gimbalctl/sweep/runtime_session.py",
    "src/gimbalctl/sweep/runtime_run.py",
    "src/gimbalctl/hardware/gpio.py",
    "src/gimbalctl/motion/axis_planner.py",
    "src/gimbalctl/motion/coordinated_planner.py",
    "src/gimbalctl/motion/coordinated_path_planning.py",
    "src/gimbalctl/motion/axis_position_state.py",
    "src/gimbalctl/motion/profiles.py",
    "src/gimbalctl/motion/value_types.py",
    "src/gimbalctl/motion/runtime.py",
    "src/gimbalctl/motion/runtime_model.py",
    "src/gimbalctl/motion/runtime_configuration.py",
    "src/gimbalctl/motion/runtime_references.py",
    "src/gimbalctl/motion/runtime_execution.py",
    "src/gimbalctl/motion/runtime_feedback_cycles.py",
    "src/gimbalctl/motion/runtime_telemetry.py",
    "src/gimbalctl/motion/runtime_diagnostics.py",
    "src/gimbalctl/motion/feedback_cycle.py",
    "src/gimbalctl/motion/feedback_cycle_capture.py",
    "src/gimbalctl/motion/axis_profiles.py",
    "src/gimbalctl/motion/position_feedback.py",
    "src/gimbalctl/motion/position_coordinates.py",
    "src/gimbalctl/motion/position_controller.py",
    "src/gimbalctl/motion/snapshot.py",
    "src/gimbalctl/motion/send_trace.py",
    "src/gimbalctl/motion/coordinated_retarget.py",
    "src/gimbalctl/motion/operator_path.py",
    "src/gimbalctl/motion/pointing_geometry.py",
    "src/gimbalctl/motion/trajectory_polynomial.py",
    "src/gimbalctl/motion/f5_feedforward.py",
    "src/gimbalctl/can/f5_pacer.py",
    "src/gimbalctl/can/f5_pacer_constants.py",
    "src/gimbalctl/can/f5_pacer_protocol.py",
    "src/gimbalctl/can/f5_pacer_core.py",
    "src/gimbalctl/can/f5_pacer_runner.py",
    "src/gimbalctl/can/f5_pacer_stream.py",
    "src/gimbalctl/service/status_response_cache.py",
    "src/gimbalctl/motion/studies/speed_ladder_archive.py",
    "src/gimbalctl/motion/studies/duration_archive.py",
    "src/gimbalctl/service/mutation_idempotency.py",
    "src/gimbalctl/service/release_identity.py",
    "src/gimbalctl/phase1/archive/store.py",
    "src/gimbalctl/phase1/archive/reader.py",
    "src/gimbalctl/phase1/archive/sealing.py",
    "src/gimbalctl/phase1/archive/verification.py",
    "src/gimbalctl/phase1/capture_session.py",
    "src/gimbalctl/phase1/encoder/capture.py",
    "src/gimbalctl/phase1/encoder/evidence.py",
    "src/gimbalctl/phase1/evidence/session.py",
    "src/gimbalctl/phase1/archive/evidence.py",
    "src/gimbalctl/phase1/archive/evidence_schema.py",
    "src/gimbalctl/phase1/evidence/window.py",
    "src/gimbalctl/phase1/evidence/reducer.py",
    "src/gimbalctl/phase1/motion_acceptance.py",
    "src/gimbalctl/phase1/rate/qualification.py",
    "src/gimbalctl/phase1/rate/workflow.py",
    "src/gimbalctl/phase1/path.py",
    "src/gimbalctl/phase1/search_policy.py",
    "src/gimbalctl/phase1/validation.py",
    "src/gimbalctl/phase1/session_ports.py",
    "src/gimbalctl/phase1/session_recorder.py",
    "src/gimbalctl/phase1/candidate/session.py",
    "src/gimbalctl/phase1/candidate/control.py",
    "src/gimbalctl/can/owner_control.py",
    "src/gimbalctl/phase1/control.py",
    "src/gimbalctl/phase1/coordinator.py",
    "src/gimbalctl/phase1/coordinator_contracts.py",
    "src/gimbalctl/phase1/tref_search.py",
    "src/gimbalctl/phase1/application.py",
    "src/gimbalctl/encoder/stationary_capture.py",
    "src/gimbalctl/encoder/stationary_preflight_evidence.py",
    "src/gimbalctl/encoder/stationary_preflight_probe.py",
    "src/gimbalctl/encoder/auto_return_capture.py",
    "tools/control_runtime/can_bus_session.py",
    "tools/control_runtime/encoder_capture_coordinator.py",
    "tools/control_runtime/speed_lease_registry.py",
    "tools/control_runtime/position_control_service.py",
    "tools/control_runtime/position_command_writer.py",
    "tools/control_runtime/motor_power_service.py",
    "tools/control_runtime/control_event_journal.py",
    "tools/control_runtime/speed_motion_trace.py",
    "tools/gimbal_control_api.py",
    "tools/control_runtime/state_constants.py",
    "tools/control_runtime/state_helpers.py",
    "tools/control_runtime/state_diagnostics.py",
    "tools/control_runtime/state_speed_commands.py",
    "tools/control_runtime/state_speed_safety.py",
    "tools/control_runtime/state_motion_loop.py",
    "tools/control_runtime/state_position_reference.py",
    "tools/control_runtime/state_power.py",
    "tools/control_runtime/state_can_transport.py",
    "tools/control_runtime/state_experiment_capture.py",
    "tools/control_runtime/state_stationary_capture.py",
    "tools/control_runtime/state_f5_stream.py",
    "tools/control_runtime/state_status_health.py",
    "tools/control_runtime/state_shutdown.py",
    "tools/control_runtime/state_motor_status.py",
    "tools/control_runtime/encoder_auto_return_capture_routes.py",
    "tools/phase1_api/candidate_routes.py",
    "tools/phase1_api/candidate_api_adapter.py",
    "tools/control_runtime/monolithic_can_owner_adapter.py",
    "tools/phase1_api/study_api_adapter.py",
    "tools/phase1_api/study_service.py",
    "tools/phase1_api/study_routes.py",
    "tools/phase1_api/rate_trial_port.py",
    "tools/phase1_api/rate_trial_operation.py",
    "tools/phase1_api/study_candidate_port.py",
    "tools/phase1_api/candidate_service.py",
    "tools/phase1_api/candidate_operation.py",
    "tools/phase1_api/candidate_feedback.py",
    "tools/phase1_api/candidate_cleanup.py",
    "tools/phase1_api/candidate_capture.py",
    "tools/control_runtime/motion_trace_capture.py",
    "tools/phase1_api/candidate_window.py",
    "tools/phase1_api/candidate_evidence.py",
    "tools/control_runtime/encoder_poll_capture_routes.py",
    "tools/gimbal_camera_host.py",
)
CONTROL_RUNTIME_PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "legacy_monolith_is_active",
        "control_api_healthy",
        "motor_power_gpio17_is_low",
        "gpio17_pin_readback_low",
        "speed_leases_idle",
        "experiment_runtime_idle",
        "motion_duration_study_idle",
        "motion_speed_ladder_idle",
        "planned_motion_is_idle",
        "no_imu_capture_active",
        "fixed_can_device_is_present",
        "can_device_has_no_foreign_owner",
        "split_control_core_is_inactive",
        "release_root_is_managed",
        "release_destination_is_unused",
        "phase1_archive_root_is_real_and_user_writable",
        "runtime_dropin_is_absent_or_managed",
        "tailnet_api_listener_is_expected",
        "tailnet_gate_is_available",
        "panel_state_is_readable",
        "systemd_state_is_readable",
        "privileged_execution_available",
    }
)
CONTROL_RUNTIME_RUNTIME_CHECKS = frozenset(
    {
        "api_service_active",
        "current_release_matches",
        "process_release_matches",
        "loaded_artifact_hashes_match",
        "api_status_ready",
        "tilt_ratio_is_four_to_one",
        "planned_position_mode_is_100hz",
        "phase1_archive_write_access_is_active",
        "realtime_priority_limit_is_active",
        "api_kill_mode_is_control_group",
        "motor_power_gpio17_unchanged",
        "gpio17_pin_readback_low",
        "panel_service_restored",
        "imu_observer_unchanged",
        "imu_observer_ready",
        "other_services_unchanged",
        "can_device_has_no_foreign_owner",
        "systemd_state_is_readable",
        "tailnet_api_listener_is_expected",
    }
)
CAMERA_STREAM_ARTIFACTS = (
    "deploy/units/pan-tilt-gimbal-camera.service",
    "deploy/config/pan-tilt-gimbal-camera-mediamtx.yml",
    "tools/gimbal_camera_stream_supervisor.py",
)
CAMERA_STREAM_PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_pi4",
        "tailscale_running",
        "tailnet_ipv4_matches",
        "camera_detected",
        "mediamtx_version_supported",
        "service_account_ready",
        "unit_owned_or_absent",
        "unit_dropins_absent",
        "config_parent_safe",
        "config_owned_or_absent",
        "supervisor_parent_safe",
        "supervisor_owned_or_absent",
        "backup_root_safe",
        "release_lock_path_safe",
        "camera_ports_available",
        "tailnet_serve_route_ready",
        "candidate_config_is_tailnet_only",
        "candidate_supervisor_is_loopback_probe_only",
        "candidate_unit_is_off_at_boot",
        "privileged_execution_available",
    }
)
CAMERA_STREAM_RUNTIME_CHECKS = frozenset(
    {
        "unit_installed",
        "config_installed",
        "supervisor_installed",
        "service_inactive",
        "service_disabled",
        "unit_dropins_absent",
        "unit_hash_matches",
        "config_hash_matches",
        "supervisor_hash_matches",
        "runtime_file_ownership_and_modes",
        "tailnet_bindings_exact",
        "readiness_probe_loopback_only",
        "recording_disabled",
        "mediamtx_version_supported",
        "camera_detected",
        "tailnet_serve_route_preserved",
        "preserved_services_unchanged",
        "camera_ports_unbound",
    }
)
CAMERA_STREAM_PRESERVED_SERVICES = frozenset(
    {
        "pan-tilt-gimbal-api.service",
        "pan-tilt-gimbal-control.service",
        "pan-tilt-gimbal-panel.service",
        "pan-tilt-gimbal-imu-observer.service",
        "pan-tilt-gimbal-fan-api.service",
        "pan-tilt-gimbal-tft-display.service",
        "p900-gpio-safe-off.service",
    }
)
IMU_OBSERVER_ARTIFACTS = (
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/hardware/__init__.py",
    "src/gimbalctl/service/__init__.py",
    "src/gimbalctl/hardware/imu.py",
    "src/gimbalctl/hardware/imu_stream.py",
    "src/gimbalctl/service/release_identity.py",
    "tools/gimbal_imu_observer.py",
    "tools/imu_observer/__init__.py",
    "tools/imu_observer/config.py",
    "tools/imu_observer/i2c_driver.py",
    "tools/imu_observer/observation_support.py",
    "tools/imu_observer/capture.py",
    "tools/release/deploy_imu_observer.py",
    "deploy/units/pan-tilt-gimbal-imu-observer-release.conf",
)
IMU_OBSERVER_PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_pi4",
        "tailscale_running",
        "observer_active_and_enabled",
        "sensor_is_fresh_at_52hz",
        "i2c_device_owned_only_by_observer",
        "motor_api_healthy",
        "motor_power_state_readable",
        "no_active_imu_capture",
        "experiment_runtime_is_idle",
        "observer_runtime_policy_is_expected",
        "release_tree_accessible_by_service",
        "release_root_and_current_managed",
        "dropin_is_absent_or_managed",
        "stream_port_free_or_owned_by_observer",
        "release_destination_unused",
        "privileged_execution_available",
    }
)
IMU_OBSERVER_RUNTIME_CHECKS = frozenset(
    {
        "service_active",
        "service_enabled",
        "current_release_matches",
        "process_release_matches",
        "loaded_artifact_hashes_match",
        "sensor_state_ready",
        "gyro_sample_rate_is_52hz",
        "accel_sample_rate_is_52hz",
        "sensor_gap_within_one_period_tolerance",
        "sensor_gap_estimates_are_zero",
        "gyro_sse_stream_is_52hz",
        "accel_sse_stream_is_52hz",
        "gyro_sse_arrival_is_52hz",
        "accel_sse_arrival_is_52hz",
        "sse_stream_has_no_drops",
        "stream_listener_is_loopback_only",
        "i2c_device_owned_only_by_observer",
        "observer_runtime_policy_is_expected",
        "release_tree_accessible_by_service",
        "other_service_processes_unchanged",
        "motor_power_state_unchanged",
    }
)
IMU_OBSERVER_PRESERVED_SERVICES = frozenset(
    {
        "pan-tilt-gimbal-api.service",
        "pan-tilt-gimbal-control.service",
        "p900-fan-api.service",
        "pan-tilt-gimbal-panel.service",
        "pan-tilt-gimbal-tft-display.service",
        "p900-gpio-safe-off.service",
        "p900-imu-observer.service",
    }
)
TAILNET_PANEL_RUNTIME_ARTIFACTS = (
    "tools/gimbal_panel.py",
    "web/cooling/control.mjs",
    "web/cooling/curve.mjs",
    "web/cooling/live.mjs",
    "web/cooling/model.mjs",
    "web/cooling/page.mjs",
    "web/cooling/readouts.mjs",
    "web/core/api.mjs",
    "web/core/control-api.mjs",
    "web/core/control-client.mjs",
    "web/core/poll.mjs",
    "web/core/store.mjs",
    "web/core/stream.mjs",
    "web/host-cooling.html",
    "web/motor-cooling.html",
    "web/motor.html",
    "web/motor/axis-card.mjs",
    "web/motor/camera.mjs",
    "web/motor/can-health.mjs",
    "web/motor/can-panel.mjs",
    "web/motor/derive.mjs",
    "web/motor/diagnose.mjs",
    "web/motor/interlocks.mjs",
    "web/motor/limits-panel.mjs",
    "web/motor/mode.mjs",
    "web/motor/model.mjs",
    "web/motor/motor.css",
    "web/motor/page.mjs",
    "web/motor/pose-controls.mjs",
    "web/motor/pose-gates.mjs",
    "web/motor/pose-panel.mjs",
    "web/motor/pose.mjs",
    "web/motor/power-bar.mjs",
    "web/motor/snapshot.mjs",
    "web/motor/speed-math.mjs",
    "web/motor/speed.mjs",
    "web/motor/stop-requests.mjs",
    "web/motor/stop.mjs",
    "web/motor/trajectory-charts.mjs",
    "web/motor/trajectory-model.mjs",
    "web/shell.css",
    "web/shell.mjs",
    "web/system.html",
    "web/system/display-card.mjs",
    "web/system/display-mirror.mjs",
    "web/system/events-card.mjs",
    "web/system/health-card.mjs",
    "web/system/labels.mjs",
    "web/system/link-card.mjs",
    "web/system/model.mjs",
    "web/system/page.mjs",
    "web/system/releases-card.mjs",
    "web/system/system.css",
    "web/system/verdict.mjs",
    "web/ui/chart.mjs",
    "web/ui/controls.mjs",
    "web/ui/dom.mjs",
    "web/ui/format.mjs",
    "web/ui/legend.mjs",
    "web/ui/tile.mjs",
    "src/gimbalctl/panel/imu_stream.py",
    "src/gimbalctl/panel/web_assets.py",
    "src/gimbalctl/service/release_identity.py",
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/panel/__init__.py",
    "src/gimbalctl/service/__init__.py",
    "tools/release/deploy_tailnet_panel.py",
)
TAILNET_PANEL_UNIT = "deploy/units/pan-tilt-gimbal-panel.service"
TAILNET_PANEL_ARTIFACTS = (*TAILNET_PANEL_RUNTIME_ARTIFACTS, TAILNET_PANEL_UNIT)
TAILNET_PANEL_PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_pi4",
        "tailscale_running",
        "tailnet_https_ready",
        "motor_api_healthy",
        "fan_api_healthy",
        "tft_renderer_preview_ready",
        "panel_port_available_or_managed",
        "serve_config_empty_or_managed",
        "managed_unit_or_absent",
        "managed_paths_safe",
        "sudo_noninteractive_available",
    }
)
TAILNET_PANEL_RUNTIME_CHECKS = frozenset(
    {
        "service_active",
        "service_enabled",
        "current_release_matches",
        "process_release_matches",
        "loaded_artifact_hashes_match",
        "page_served",
        "display_preview_endpoint_healthy",
        "motor_api_proxy_healthy",
        "fan_api_proxy_healthy",
        "tailscale_https_route_ready",
        "listener_is_loopback_only",
    }
)
TAILNET_PANEL_PRESERVED_SERVICES = frozenset(
    {
        "pan-tilt-gimbal-api.service",
        "p900-fan-api.service",
        "pan-tilt-gimbal-imu-observer.service",
        "pan-tilt-gimbal-tft-display.service",
    }
)
FAN_CONTROL_PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_raspberry_pi_4",
        "privileged_tools_available",
        "boot_config_is_regular_and_safe",
        "boot_overlay_directory_is_safe",
        "candidate_archive_and_unit_validate",
        "fan_api_is_healthy_and_cpu_settings_are_readable",
        "cpu_fan_settings_are_valid_for_migration",
        "motor_api_is_healthy_and_can_owner_is_ready",
        "motor_api_pid_is_readable",
        "gpio17_state_is_readable",
        "fan_service_paths_are_absent_or_managed",
        "fan_pwm_pin_is_absent_or_open_drain",
        "service_port_is_available_or_owned_by_fan_api",
        "preserved_service_states_are_readable",
        "release_lock_is_available",
    }
)
FAN_CONTROL_RUNTIME_CHECKS = frozenset(
    {
        "fan_service_active",
        "fan_service_enabled",
        "active_release_link_matches",
        "runtime_release_id_matches",
        "runtime_artifact_hashes_match",
        "cpu_fan_api_healthy",
        "cpu_fan_profile_preserved",
        "nidec_fan_api_healthy",
        "nidec_pwm_period_is_10hz",
        "nidec_pwm_gpio_is_open_drain",
        "nidec_auto_control_is_safe",
        "q3_tracks_required_cooling_output",
        "legacy_p900_fan_service_is_inactive",
        "motor_api_service_unchanged",
        "motor_api_pid_unchanged",
        "motor_can_owner_is_healthy",
        "gpio17_physical_state_unchanged",
        "preserved_service_states_unchanged",
        "nidec_pwm_overlay_is_loaded_and_persistent",
        "one_wire_overlay_is_persistent",
        "hardware_pwm_overlay_is_loaded_and_persistent",
        "reboot_was_not_performed",
    }
)
FAN_CONTROL_PRESERVED_SERVICES = frozenset(
    {
        "pan-tilt-gimbal-api.service",
        "pan-tilt-gimbal-control.service",
        "pan-tilt-gimbal-panel.service",
        "pan-tilt-gimbal-imu-observer.service",
        "pan-tilt-gimbal-tft-display.service",
        "pan-tilt-gimbal-tft-backlight.service",
    }
)
MIGRATION_ARTIFACTS = (
    "tools/gimbal_tft_display.py",
    "deploy/units/pan-tilt-gimbal-tft-display.service",
    "deploy/host-scripts/pan-tilt-gimbal-tft-backlight-on.sh",
    "deploy/units/pan-tilt-gimbal-tft-backlight.service",
    "deploy/config/pan-tilt-gimbal-st7789-config.txt",
)
TFT_STATUS_DEPLOYER = "tools/release/deploy_tft_status.py"
TFT_DISPLAY_PACKAGE_ARTIFACTS = (
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/telemetry/__init__.py",
    "src/gimbalctl/telemetry/imu_sse.py",
    "src/gimbalctl/display/__init__.py",
    "src/gimbalctl/display/attitude.py",
    "src/gimbalctl/display/canvas.py",
    "src/gimbalctl/display/history.py",
    "src/gimbalctl/display/layout.py",
    "src/gimbalctl/display/model.py",
    "src/gimbalctl/display/runtime.py",
    "src/gimbalctl/display/scaling.py",
    "src/gimbalctl/display/sources.py",
    "src/gimbalctl/display/widgets.py",
)
TFT_STATUS_ARTIFACTS = (
    "tools/gimbal_tft_display.py",
    TFT_STATUS_DEPLOYER,
    "deploy/units/pan-tilt-gimbal-tft-display.service",
    *TFT_DISPLAY_PACKAGE_ARTIFACTS,
)
TFT_STATUS_PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_pi4",
        "display_service_active_and_enabled",
        "backlight_service_active",
        "backlight_service_enabled",
        "tft_driver_and_framebuffer_ready",
        "installed_unit_matches_source_base",
        "installed_renderer_matches_source_base",
        "current_process_matches_installed_renderer",
        "current_screen_frame_is_fresh",
        "release_dropin_is_managed",
        "preserved_services_readable",
        "gpio17_readable",
        "framebuffer_console_unbound",
        "framebuffer_writer_is_renderer",
        "kernel_fbcon_boot_argument_is_safe",
    }
)
TFT_STATUS_RUNTIME_CHECKS = frozenset(
    {
        "service_active",
        "service_enabled",
        "process_release_matches",
        "loaded_renderer_hash_matches",
        "unit_matches_candidate",
        "loaded_display_package_hash_matches",
        "status_release_matches",
        "frame_is_fresh_and_hashed",
        "frame_mode_is_240x320",
        "frame_sequence_advanced",
        "preserved_services_unchanged_at_apply",
        "gpio17_unchanged_at_apply",
        "fbcon_boot_argument_persisted",
        "fbcon_mapping_is_safe",
        "framebuffer_console_unbound",
        "framebuffer_writer_is_renderer",
    }
)
TFT_STATUS_PRESERVED_SERVICES = frozenset(
    {
        "pan-tilt-gimbal-api.service",
        "pan-tilt-gimbal-control.service",
        "pan-tilt-gimbal-imu-observer.service",
        "p900-fan-api.service",
        "pan-tilt-gimbal-panel.service",
        "pan-tilt-gimbal-tft-backlight.service",
        "p900-gpio-safe-off.service",
    }
)
GENERATED_FIRMWARE_PATH = "generated/gimbal-st7789.bin"
MAX_PREFLIGHT_AGE = timedelta(minutes=5)
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")
MIGRATION_PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_pi4",
        "legacy_renderer_active_and_enabled",
        "legacy_backlight_active_and_enabled",
        "gimbal_api_active",
        "imu_observer_active",
        "new_tft_paths_unowned",
        "legacy_boot_include_exact",
        "cmdline_cursor_setting_safe",
        "cmdline_fbcon_setting_safe",
        "framebuffer_console_identified",
        "framebuffer_console_bind_sysfs_writable",
        "framebuffer_topology_single_tft_fb0",
        "legacy_runtime_panel_and_driver_present",
        "gpio17_output_state_readable",
        "migration_lock_clear",
        "privileged_read_checks_available",
    }
)


class ReleaseError(Exception):
    """A fail-closed release validation or execution error."""


def _service(unit: str, action: str) -> dict[str, str]:
    return {"host": LYRA_HOST, "unit": unit, "action": action}


COMPONENTS: dict[str, dict[str, Any]] = {
    "legacy-tft-migration": {
        "description": "One-time migration from the P900-labelled TFT stack to the Pan-Tilt stack",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [
            _service("p900-tft-display.service", "stop"),
            _service("p900-tft-display.service", "disable"),
            _service("p900-tft-backlight.service", "stop"),
            _service("p900-tft-backlight.service", "disable"),
            _service("pan-tilt-gimbal-tft-backlight.service", "enable-and-start"),
            _service("pan-tilt-gimbal-tft-display.service", "enable-and-start"),
        ],
        "deployer": MIGRATION_DEPLOYER,
        "artifact_paths": list(MIGRATION_ARTIFACTS),
        "generated_artifacts": [GENERATED_FIRMWARE_PATH],
        "deployer_sha256": APPROVED_MIGRATION_DEPLOYER_SHA256,
        "supported": True,
        "introduced_by": APPROVED_MIGRATION_COMMIT,
        "reason": None,
    },
    "gimbal-control-runtime": {
        "description": "Existing monolithic CAN owner, planned-position controller, and shared runtime dependencies",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [_service("pan-tilt-gimbal-api.service", "restart")],
        "deployer": CONTROL_RUNTIME_DEPLOYER,
        "artifact_paths": list(CONTROL_RUNTIME_ARTIFACTS),
        "generated_artifacts": [],
        "deployer_sha256": APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256,
        "adapter_engine": CONTROL_RUNTIME_ENGINE,
        "adapter_engine_sha256": APPROVED_CONTROL_RUNTIME_ENGINE_SHA256,
        "supported": True,
        "reason": None,
    },
    "gimbal-api": {
        "description": "Split CAN control core and HTTP API facade",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [
            _service("pan-tilt-gimbal-control.service", "restart"),
            _service("pan-tilt-gimbal-api.service", "restart"),
        ],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "The split API/core stack requires a separately reviewed atomic owner-handoff release adapter.",
    },
    "imu-observer": {
        "description": "Non-actuating IMU and encoder observer",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [_service("pan-tilt-gimbal-imu-observer.service", "restart")],
        "deployer": IMU_OBSERVER_DEPLOYER,
        "artifact_paths": list(IMU_OBSERVER_ARTIFACTS),
        "generated_artifacts": [],
        "deployer_sha256": APPROVED_IMU_OBSERVER_DEPLOYER_SHA256,
        "supported": True,
        "introduced_by": None,
        "reason": None,
    },
    "fan-control": {
        "description": "Shared Pi and Nidec fan API, PWM, power gate, and temperature inputs",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [
            _service("p900-fan-api.service", "stop"),
            _service("pan-tilt-gimbal-fan-api.service", "enable-and-start"),
        ],
        "deployer": FAN_CONTROL_DEPLOYER,
        "artifact_paths": list(FAN_CONTROL_ARTIFACTS),
        "generated_artifacts": [],
        "deployer_sha256": APPROVED_FAN_CONTROL_DEPLOYER_SHA256,
        "adapter_engine": FAN_CONTROL_ENGINE,
        "adapter_engine_sha256": APPROVED_FAN_CONTROL_ENGINE_SHA256,
        "supported": True,
        "reason": None,
    },
    "camera-stream": {
        "description": "Raspberry Pi Camera Module stream",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [_service("pan-tilt-gimbal-camera.service", "install-disabled")],
        "deployer": CAMERA_STREAM_DEPLOYER,
        "artifact_paths": list(CAMERA_STREAM_ARTIFACTS),
        "generated_artifacts": [],
        "deployer_sha256": APPROVED_CAMERA_STREAM_DEPLOYER_SHA256,
        "adapter_engine": CAMERA_STREAM_ENGINE,
        "adapter_engine_sha256": APPROVED_CAMERA_STREAM_ENGINE_SHA256,
        "supported": True,
        "reason": None,
    },
    "gpio-safety": {
        "description": "GPIO17 safety guard",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [_service("p900-gpio-safe-off.service", "never-restart")],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "The GPIO17 safety service is excluded from automatic release actions.",
    },
    "network-watchdog": {
        "description": "Network watchdog service and timer",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [
            _service("pan-tilt-gimbal-network-watchdog.service", "restart"),
            _service("pan-tilt-gimbal-network-watchdog.timer", "restart"),
        ],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "No compatible component deployer is registered.",
    },
    "tailscale-watchdog": {
        "description": "Tailscale watchdog service and timer",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [
            _service("pan-tilt-gimbal-tailscale-watchdog.service", "restart"),
            _service("pan-tilt-gimbal-tailscale-watchdog.timer", "restart"),
        ],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "No compatible component deployer is registered.",
    },
    "local-panel": {
        "description": "Operator panel process",
        "host": "caller-host",
        "target": None,
        "services": [{"host": "caller-host", "unit": "com.chenliangyu.pan-tilt-gimbal-panel", "action": "restart"}],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "The launch host is the planning machine; no remote panel deployer is registered.",
    },
    "tailnet-panel": {
        "description": "Lyra-hosted, tailnet-only HTTPS operator panel",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [_service("pan-tilt-gimbal-panel.service", "restart")],
        "deployer": TAILNET_PANEL_DEPLOYER,
        "artifact_paths": list(TAILNET_PANEL_ARTIFACTS),
        "generated_artifacts": [],
        "deployer_sha256": APPROVED_TAILNET_PANEL_DEPLOYER_SHA256,
        "supported": True,
        "reason": None,
    },
    "python-runtime-config": {
        "description": "Python interpreter or dependency configuration",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [
            _service("pan-tilt-gimbal-api.service", "restart"),
            _service("pan-tilt-gimbal-imu-observer.service", "restart"),
            _service("pan-tilt-gimbal-fan-api.service", "restart"),
        ],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "Runtime-wide configuration changes need a separately reviewed release adapter.",
    },
    "operator-tools": {
        "description": "Manually invoked diagnostic or analysis tools",
        "host": "operator-workstation",
        "target": None,
        "services": [],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "Operator tools are not installed by this service release CLI.",
    },
    "release-tooling": {
        "description": "Release CLI, tests, and release documentation",
        "host": "repository",
        "target": None,
        "services": [],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "Release-control files are not target runtime artifacts.",
    },
    "validation": {
        "description": "Automated tests",
        "host": "repository",
        "target": None,
        "services": [],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "Test files are not target runtime artifacts.",
    },
    "documentation": {
        "description": "Documentation",
        "host": "repository",
        "target": None,
        "services": [],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "Documentation is not transferred to Lyra.",
    },
    "cad-assets": {
        "description": "CAD source or generated models",
        "host": "repository",
        "target": None,
        "services": [],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "CAD assets are not target runtime artifacts.",
    },
    "experiment-evidence": {
        "description": "Experiment plans, evidence, and results",
        "host": "repository",
        "target": None,
        "services": [],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "Experiment evidence is preserved and never deployed by this CLI.",
    },
    "tft-display-deployer": {
        "description": "Initial TFT display deploy helper (not approved for release apply)",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [_service("pan-tilt-gimbal-tft-display.service", "enable-and-start")],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "Initial TFT deployment is intentionally refused; use only the approved legacy migration component.",
    },
    "tft-status-deployer": {
        "description": "Manifest-bound TFT renderer and rendered-output preview",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [_service("pan-tilt-gimbal-tft-display.service", "restart")],
        "deployer": TFT_STATUS_DEPLOYER,
        "artifact_paths": list(TFT_STATUS_ARTIFACTS),
        "generated_artifacts": [],
        "deployer_sha256": APPROVED_TFT_STATUS_DEPLOYER_SHA256,
        "supported": True,
        "reason": None,
    },
    "tft-backlight-deployer": {
        "description": "Legacy TFT backlight deploy helper (not approved for release apply)",
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "services": [_service("pan-tilt-gimbal-tft-backlight.service", "enable-and-start")],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "The legacy TFT backlight deployer is not an approved release adapter.",
    },
    "repository-metadata": {
        "description": "Repository metadata",
        "host": "repository",
        "target": None,
        "services": [],
        "deployer": None,
        "artifact_paths": [],
        "generated_artifacts": [],
        "deployer_sha256": None,
        "supported": False,
        "reason": "Repository metadata is not transferred to Lyra.",
    },
}

# The monolithic control-runtime adapter briefly stops the Lyra panel while it
# replaces the CAN owner, then starts it again only when it was active before.
# This is separate from the selected component's normal service action and is
# sealed into that component's manifest record and selection digest.
COMPONENT_ANCILLARY_SERVICE_EFFECTS = {component_id: [] for component_id in COMPONENTS}
COMPONENT_ANCILLARY_SERVICE_EFFECTS["gimbal-control-runtime"] = [
    {
        "host": LYRA_HOST,
        "unit": "pan-tilt-gimbal-panel.service",
        "effect": "stop-and-start-if-active-before-release",
    }
]

COMPONENT_HOST_ALLOWLIST = {
    "legacy-tft-migration": LYRA_HOST,
    "gimbal-control-runtime": LYRA_HOST,
    "gimbal-api": LYRA_HOST,
    "imu-observer": LYRA_HOST,
    "fan-control": LYRA_HOST,
    "camera-stream": LYRA_HOST,
    "gpio-safety": LYRA_HOST,
    "network-watchdog": LYRA_HOST,
    "tailscale-watchdog": LYRA_HOST,
    "local-panel": "caller-host",
    "tailnet-panel": LYRA_HOST,
    "python-runtime-config": LYRA_HOST,
    "operator-tools": "operator-workstation",
    "release-tooling": "repository",
    "validation": "repository",
    "documentation": "repository",
    "cad-assets": "repository",
    "experiment-evidence": "repository",
    "tft-display-deployer": LYRA_HOST,
    "tft-status-deployer": LYRA_HOST,
    "tft-backlight-deployer": LYRA_HOST,
    "repository-metadata": "repository",
}
SERVICE_ACTION_ALLOWLIST: dict[str, frozenset[tuple[str, str]]] = {
    "legacy-tft-migration": frozenset(
        {
            ("p900-tft-display.service", "stop"),
            ("p900-tft-display.service", "disable"),
            ("p900-tft-backlight.service", "stop"),
            ("p900-tft-backlight.service", "disable"),
            ("pan-tilt-gimbal-tft-backlight.service", "enable-and-start"),
            ("pan-tilt-gimbal-tft-display.service", "enable-and-start"),
        }
    ),
    "gimbal-control-runtime": frozenset(
        {
            ("pan-tilt-gimbal-api.service", "restart"),
        }
    ),
    "gimbal-api": frozenset(
        {
            ("pan-tilt-gimbal-control.service", "restart"),
            ("pan-tilt-gimbal-api.service", "restart"),
        }
    ),
    "imu-observer": frozenset({("pan-tilt-gimbal-imu-observer.service", "restart")}),
    "fan-control": frozenset(
        {
            ("p900-fan-api.service", "stop"),
            ("pan-tilt-gimbal-fan-api.service", "enable-and-start"),
        }
    ),
    "camera-stream": frozenset({("pan-tilt-gimbal-camera.service", "install-disabled")}),
    "gpio-safety": frozenset({("p900-gpio-safe-off.service", "never-restart")}),
    "network-watchdog": frozenset(
        {
            ("pan-tilt-gimbal-network-watchdog.service", "restart"),
            ("pan-tilt-gimbal-network-watchdog.timer", "restart"),
        }
    ),
    "tailscale-watchdog": frozenset(
        {
            ("pan-tilt-gimbal-tailscale-watchdog.service", "restart"),
            ("pan-tilt-gimbal-tailscale-watchdog.timer", "restart"),
        }
    ),
    "local-panel": frozenset({("com.chenliangyu.pan-tilt-gimbal-panel", "restart")}),
    "tailnet-panel": frozenset({("pan-tilt-gimbal-panel.service", "restart")}),
    "python-runtime-config": frozenset(
        {
            ("pan-tilt-gimbal-api.service", "restart"),
            ("pan-tilt-gimbal-imu-observer.service", "restart"),
            ("pan-tilt-gimbal-fan-api.service", "restart"),
        }
    ),
    "operator-tools": frozenset(),
    "release-tooling": frozenset(),
    "validation": frozenset(),
    "documentation": frozenset(),
    "cad-assets": frozenset(),
    "experiment-evidence": frozenset(),
    "tft-display-deployer": frozenset({("pan-tilt-gimbal-tft-display.service", "enable-and-start")}),
    "tft-status-deployer": frozenset({("pan-tilt-gimbal-tft-display.service", "restart")}),
    "tft-backlight-deployer": frozenset({("pan-tilt-gimbal-tft-backlight.service", "enable-and-start")}),
    "repository-metadata": frozenset(),
}


ROLLBACK_COMPONENT_LABELS = {
    "legacy-tft-migration": "Legacy TFT",
    "gimbal-control-runtime": "Gimbal control runtime",
    "tailnet-panel": "Lyra panel",
    "imu-observer": "IMU observer",
    "tft-status-deployer": "TFT status",
    "camera-stream": "Camera stream",
    "fan-control": "shared fan control",
}


def validate_component_map() -> None:
    if set(COMPONENTS) != set(COMPONENT_HOST_ALLOWLIST) or set(COMPONENTS) != set(SERVICE_ACTION_ALLOWLIST):
        raise ReleaseError("Component map differs from its explicit host/service allowlists.")
    if set(COMPONENT_ANCILLARY_SERVICE_EFFECTS) != set(COMPONENTS):
        raise ReleaseError("Component ancillary effects differ from the explicit component map.")
    for component_id, spec in COMPONENTS.items():
        expected_host = COMPONENT_HOST_ALLOWLIST[component_id]
        expected_target = LYRA_TARGET if expected_host == LYRA_HOST else None
        if spec.get("host") != expected_host or spec.get("target") != expected_target:
            raise ReleaseError(f"Unsafe host mapping for component {component_id}.")
        services = spec.get("services")
        if not isinstance(services, list):
            raise ReleaseError(f"Invalid service list for component {component_id}.")
        actual: list[tuple[str, str]] = []
        for service in services:
            if not isinstance(service, dict) or set(service) != {"host", "unit", "action"}:
                raise ReleaseError(f"Malformed service action in component {component_id}.")
            if service.get("host") != expected_host or not isinstance(service.get("unit"), str):
                raise ReleaseError(f"Unsafe service host or unit in component {component_id}.")
            valid_unit = (
                service["unit"] == "com.chenliangyu.pan-tilt-gimbal-panel"
                if expected_host == "caller-host"
                else re.fullmatch(r"[a-z0-9][a-z0-9@_.-]*\.(?:service|timer)", service["unit"]) is not None
            )
            if not valid_unit:
                raise ReleaseError(f"Unsafe systemd unit in component {component_id}: {service['unit']!r}")
            if service.get("action") not in {
                "restart",
                "start",
                "enable-and-start",
                "stop",
                "disable",
                "never-restart",
                "install-disabled",
            }:
                raise ReleaseError(f"Unsafe service action in component {component_id}.")
            actual.append((service["unit"], service["action"]))
        if len(actual) != len(set(actual)) or set(actual) != SERVICE_ACTION_ALLOWLIST[component_id]:
            raise ReleaseError(f"Service/action set differs from allowlist for component {component_id}.")
        effects = COMPONENT_ANCILLARY_SERVICE_EFFECTS[component_id]
        if not isinstance(effects, list):
            raise ReleaseError(f"Malformed ancillary service effects for component {component_id}.")
        for effect in effects:
            if (
                not isinstance(effect, dict)
                or set(effect) != {"host", "unit", "effect"}
                or effect.get("host") != expected_host
                or effect.get("unit") not in REMOTE_UNIT_ALLOWLIST
                or effect.get("effect") != "stop-and-start-if-active-before-release"
                or component_id != "gimbal-control-runtime"
                or effect.get("unit") != "pan-tilt-gimbal-panel.service"
            ):
                raise ReleaseError(f"Unsafe ancillary service effect for component {component_id}.")
    if COMPONENT_ANCILLARY_SERVICE_EFFECTS["gimbal-control-runtime"] != [
        {
            "host": LYRA_HOST,
            "unit": "pan-tilt-gimbal-panel.service",
            "effect": "stop-and-start-if-active-before-release",
        }
    ]:
        raise ReleaseError("Control-runtime ancillary panel effect differs from the reviewed lifecycle contract.")


REMOTE_UNIT_ALLOWLIST = frozenset(
    unit
    for component_id, allowed in SERVICE_ACTION_ALLOWLIST.items()
    if COMPONENT_HOST_ALLOWLIST[component_id] == LYRA_HOST
    for unit, _action in allowed
)

# Source files deleted from the control-runtime closure. They are never
# transferred; they stay classified so a plan whose base predates their
# retirement can still describe the deletion instead of refusing as unmapped.
RETIRED_CONTROL_RUNTIME_PATHS = frozenset({
    "src/gimbalctl/motion_speed_ladder_runtime.py",
    "src/gimbalctl/motion_duration_study_runtime.py",
    "src/gimbalctl/motion.py",
}) | frozenset(
    path for path, component in RETIRED_PATH_COMPONENTS.items() if component == "gimbal-control-runtime"
)
CONTROL_RUNTIME_PATHS = set(CONTROL_RUNTIME_ARTIFACTS) | RETIRED_CONTROL_RUNTIME_PATHS | {
    # Read-only API startup guard is interpreted by the runtime release tool
    # but is not transferred as an application artifact.
    "tools/gimbal_control_start_guard.py",
}
GIMBAL_API_PATHS = {
    "src/gimbalctl/service/control_rpc.py",
    "tools/gimbal_control_core.py",
    "tools/gimbal_control_api_facade.py",
    "deploy/units/pan-tilt-gimbal-control.service",
    "deploy/units/pan-tilt-gimbal-api.service",
    "deploy/units/pan-tilt-gimbal-api.service.d/90-control-facade.conf",
}
FAN_PATHS = {
    "src/gimbalctl/hardware/cooling_api.py",
    "src/gimbalctl/hardware/fan.py",
    "src/gimbalctl/hardware/fan_constants.py",
    "src/gimbalctl/hardware/fan_outputs.py",
    "src/gimbalctl/hardware/fan_sensors.py",
    "src/gimbalctl/hardware/fan_pins.py",
    "deploy/config/fan-pins.json",
    "tools/gimbal_fan_api.py",
    FAN_CONTROL_ENGINE,
    "tools/gimbal_fan_failsafe.py",
    "deploy/units/pan-tilt-gimbal-fan-api.service",
    "deploy/config/gimbal-nidec-pwm-overlay.dts",
    FAN_CONTROL_DEPLOYER,
}
OBSERVER_PATHS = {
    "src/gimbalctl/hardware/imu.py",
    "src/gimbalctl/hardware/imu_stream.py",
    "tools/gimbal_imu_observer.py",
    "tools/imu_observer/__init__.py",
    "tools/imu_observer/config.py",
    "tools/imu_observer/i2c_driver.py",
    "tools/imu_observer/observation_support.py",
    "tools/imu_observer/capture.py",
    "tools/release/deploy_imu_observer.py",
    "deploy/units/pan-tilt-gimbal-imu-observer.service",
    "deploy/units/pan-tilt-gimbal-imu-observer-release.conf",
    IMU_OBSERVER_DEPLOYER,
    "deploy/installers/deploy-gimbal-imu-observer.sh",
}
LOCAL_PANEL_PATHS = {"deploy/config/com.chenliangyu.pan-tilt-gimbal-panel.plist"}
TAILNET_PANEL_PATHS = set(TAILNET_PANEL_ARTIFACTS) | {TAILNET_PANEL_DEPLOYER}
OPERATOR_TOOL_PATHS = {
    "tools/diagnostics/__init__.py",
    "tools/reports/__init__.py",
    "tools/diagnostics/can_probe.py",
    "tools/reports/encoder_log_report.py",
    "tools/diagnostics/imu_motion_test.py",
    "tools/diagnostics/imu_motion/__init__.py",
    "tools/diagnostics/imu_motion/definitions.py",
    "tools/diagnostics/imu_motion/sensor_io.py",
    "tools/diagnostics/imu_motion/motion_analysis.py",
    "tools/diagnostics/imu_motion/gimbal_api.py",
    "tools/diagnostics/imu_motion/readiness_checks.py",
    "tools/diagnostics/imu_motion/motion_execution.py",
    "tools/diagnostics/imu_motion/observer.py",
    "tools/diagnostics/imu_motion/steady_speed_test.py",
    "tools/reports/motion_speed_ladder_fetch.py",
    "tools/reports/position_experiment_report.py",
    "tools/reports/sweep_report.py",
    "tools/reports/motion_duration_study_report.py",
    "tools/reports/phase1_encoder_archive_report.py",
}
PHASE1_STUDY_SOURCE_PATHS = {
    "src/gimbalctl/phase1/application.py",
    "src/gimbalctl/phase1/archive/store.py",
    "src/gimbalctl/phase1/archive/reader.py",
    "src/gimbalctl/phase1/archive/sealing.py",
    "src/gimbalctl/phase1/archive/verification.py",
    "src/gimbalctl/phase1/capture_session.py",
    "src/gimbalctl/phase1/coordinator.py",
    "src/gimbalctl/phase1/coordinator_contracts.py",
    "src/gimbalctl/phase1/encoder/capture.py",
    "src/gimbalctl/phase1/encoder/evidence.py",
    "src/gimbalctl/phase1/encoder/metrics.py",
    "src/gimbalctl/phase1/encoder/report.py",
    "src/gimbalctl/phase1/encoder/sample.py",
    "src/gimbalctl/phase1/evidence/reducer.py",
    "src/gimbalctl/phase1/archive/evidence.py",
    "src/gimbalctl/phase1/archive/evidence_reader.py",
    "src/gimbalctl/phase1/archive/evidence_schema.py",
    "src/gimbalctl/phase1/evidence/window.py",
    "src/gimbalctl/phase1/evidence/session.py",
    "src/gimbalctl/phase1/motion_acceptance.py",
    "src/gimbalctl/phase1/path.py",
    "src/gimbalctl/phase1/rate/qualification.py",
    "src/gimbalctl/phase1/rate/workflow.py",
    "src/gimbalctl/phase1/search_policy.py",
    "src/gimbalctl/phase1/validation.py",
    "src/gimbalctl/phase1/session_ports.py",
    "src/gimbalctl/phase1/session_recorder.py",
    "src/gimbalctl/phase1/tref_search.py",
}
EXPERIMENT_SOURCE_PATHS = {
    "src/gimbalctl/motion/studies/archive.py",
    "src/gimbalctl/motion/studies/metrics.py",
    "src/gimbalctl/position_stream/__init__.py",
    "src/gimbalctl/position_stream/coordinator.py",
    "src/gimbalctl/position_stream/f5_mapping.py",
    "src/gimbalctl/position_stream/filter.py",
    "src/gimbalctl/position_stream/intent.py",
    "src/gimbalctl/position_stream/mailbox.py",
} | PHASE1_STUDY_SOURCE_PATHS
GPIO_SAFETY_PATHS = {
    "deploy/units/pan-tilt-gimbal-gpio-safe-off.service",
    "deploy/host-scripts/pan-tilt-gimbal-gpio-safe-off.sh",
}
NETWORK_WATCHDOG_PATHS = {
    "deploy/units/pan-tilt-gimbal-network-watchdog.service",
    "deploy/units/pan-tilt-gimbal-network-watchdog.timer",
    "deploy/host-scripts/pan-tilt-gimbal-network-watchdog.sh",
}
TAILSCALE_WATCHDOG_PATHS = {
    "deploy/units/pan-tilt-gimbal-tailscale-watchdog.service",
    "deploy/units/pan-tilt-gimbal-tailscale-watchdog.timer",
    "deploy/host-scripts/pan-tilt-gimbal-tailscale-watchdog.sh",
}
CAMERA_PATHS = set(CAMERA_STREAM_ARTIFACTS) | {CAMERA_STREAM_DEPLOYER, CAMERA_STREAM_ENGINE}
TFT_STATUS_PATHS = set(TFT_STATUS_ARTIFACTS)
TFT_MIGRATION_PATHS = (set(MIGRATION_ARTIFACTS) - TFT_STATUS_PATHS) | {MIGRATION_DEPLOYER}
RELEASE_TOOLING_PATHS = {
    "deploy/release-gimbal.sh",
    "deploy/installers/deploy-gimbal-api-atomic.sh",
    "deploy/installers/deploy-gimbal-imu-observer.sh",
    "deploy/installers/deploy-gimbal-serial-isolation.sh",
    CONTROL_RUNTIME_DEPLOYER,
    CONTROL_RUNTIME_ENGINE,
    "tools/release/__init__.py",
    "tools/release/gimbal_release.py",
    "tools/release/status.py",
    "tools/release/status_identity.py",
    "tools/release/retired_paths.py",
    "tools/release/runtime_status.py",
    "tests/release/test_gimbal_release.py",
    "docs/gimbal-release.md",
}
TFT_DISPLAY_DEPLOYER_PATHS = {"deploy/installers/deploy-gimbal-tft-display.sh"}
TFT_STATUS_DEPLOYER_PATHS = {"deploy/installers/deploy-gimbal-tft-status.sh"}
TFT_BACKLIGHT_DEPLOYER_PATHS = {"deploy/installers/deploy-gimbal-tft-backlight.sh"}
RUNTIME_CONFIG_PATHS = {"pyproject.toml", "uv.lock"}
REPOSITORY_METADATA_PATHS = {
    "AGENTS.md",
    "README.md",
    ".gitignore",
    ".gitattributes",
}


def _validate_relative_path(path: str) -> str:
    if not path or "\x00" in path or "\\" in path:
        raise ReleaseError(f"Unsafe repository path: {path!r}")
    try:
        path.encode("utf-8")
    except UnicodeEncodeError as error:
        raise ReleaseError("Repository paths must be valid UTF-8.") from error
    pure = PurePosixPath(path)
    if pure.is_absolute() or any(part in {"", ".", ".."} for part in pure.parts):
        raise ReleaseError(f"Unsafe repository path: {path!r}")
    normalized = pure.as_posix()
    if normalized != path:
        raise ReleaseError(f"Non-canonical repository path: {path!r}")
    return normalized


def component_for_path(path: str) -> str:
    path = _validate_relative_path(path)
    if path in TFT_STATUS_PATHS:
        return "tft-status-deployer"
    if path in TFT_MIGRATION_PATHS:
        return "legacy-tft-migration"
    if path in TFT_DISPLAY_DEPLOYER_PATHS:
        return "tft-display-deployer"
    if path in TFT_STATUS_DEPLOYER_PATHS:
        return "tft-status-deployer"
    if path in TFT_BACKLIGHT_DEPLOYER_PATHS:
        return "tft-backlight-deployer"
    if path in CONTROL_RUNTIME_PATHS:
        return "gimbal-control-runtime"
    if path in EXPERIMENT_SOURCE_PATHS:
        return "experiment-evidence"
    if path in GIMBAL_API_PATHS:
        return "gimbal-api"
    if path in OBSERVER_PATHS:
        return "imu-observer"
    if path in FAN_PATHS:
        return "fan-control"
    if path in GPIO_SAFETY_PATHS:
        return "gpio-safety"
    if path in NETWORK_WATCHDOG_PATHS:
        return "network-watchdog"
    if path in TAILSCALE_WATCHDOG_PATHS:
        return "tailscale-watchdog"
    if path in CAMERA_PATHS:
        return "camera-stream"
    if path in TAILNET_PANEL_PATHS:
        return "tailnet-panel"
    if path in LOCAL_PANEL_PATHS:
        return "local-panel"
    if path in OPERATOR_TOOL_PATHS:
        return "operator-tools"
    if path in RELEASE_TOOLING_PATHS:
        return "release-tooling"
    if path in RUNTIME_CONFIG_PATHS:
        return "python-runtime-config"
    if path in REPOSITORY_METADATA_PATHS:
        return "repository-metadata"
    if path.startswith("tests/"):
        return "validation"
    if path.startswith("docs/"):
        return "documentation"
    # TODO is a plan folder, not a blanket exemption from release mapping.
    # Markdown plans at any depth are reviewable documentation; code and
    # unfamiliar file types remain unmapped and fail closed.
    if path.startswith("TODO/") and path.endswith(".md"):
        return "documentation"
    if path.startswith("cad/"):
        return "cad-assets"
    if path.startswith("experiments/"):
        return "experiment-evidence"
    if path in RETIRED_PATH_COMPONENTS:
        return RETIRED_PATH_COMPONENTS[path]
    raise ReleaseError(f"Unmapped changed path: {path}")


def _canonical_json(value: Any) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")


def _manifest_digest(manifest: dict[str, Any]) -> str:
    unsigned = {key: value for key, value in manifest.items() if key != "manifest_sha256"}
    return hashlib.sha256(_canonical_json(unsigned)).hexdigest()


def _seal_manifest(manifest: dict[str, Any]) -> dict[str, Any]:
    sealed = dict(manifest)
    sealed["manifest_sha256"] = _manifest_digest(sealed)
    return sealed


def _runtime_selection_record(components: list[dict[str, Any]], component_id: str | None) -> dict[str, Any]:
    component = next((item for item in components if item["id"] == component_id), None) if component_id else None
    component_digest = hashlib.sha256(_canonical_json(component)).hexdigest() if component is not None else None
    selector = {"component_id": component_id, "component_sha256": component_digest}
    return {**selector, "selection_sha256": hashlib.sha256(_canonical_json(selector)).hexdigest()}


def _validate_runtime_selection(manifest: dict[str, Any], *, allow_legacy: bool = False) -> str | None:
    selection = manifest.get("runtime_selection")
    if selection is None and allow_legacy:
        return None
    if not isinstance(selection, dict) or set(selection) != {"component_id", "component_sha256", "selection_sha256"}:
        raise ReleaseError("Manifest has no valid sealed runtime component selection.")
    component_id = selection.get("component_id")
    component_digest = selection.get("component_sha256")
    if component_id is None:
        if component_digest is not None:
            raise ReleaseError("Empty runtime selection must not name a component digest.")
        expected = hashlib.sha256(_canonical_json({"component_id": None, "component_sha256": None})).hexdigest()
        if selection.get("selection_sha256") != expected:
            raise ReleaseError("Runtime component selector digest mismatch.")
        return None
    if not isinstance(component_id, str) or component_id not in COMPONENTS:
        raise ReleaseError("Runtime selection names an unknown component.")
    matches = [
        item for item in manifest.get("components", []) if isinstance(item, dict) and item.get("id") == component_id
    ]
    if len(matches) != 1:
        raise ReleaseError("Selected runtime component is not changed in this manifest.")
    component = matches[0]
    if not component.get("services"):
        raise ReleaseError("Selected component is not a runtime component.")
    if component.get("apply_supported") is not True:
        raise ReleaseError("Selected runtime component is unsupported for release apply.")
    expected_component_digest = hashlib.sha256(_canonical_json(component)).hexdigest()
    if component_digest != expected_component_digest:
        raise ReleaseError("Selected runtime component digest mismatch.")
    expected_selector_digest = hashlib.sha256(
        _canonical_json({"component_id": component_id, "component_sha256": component_digest})
    ).hexdigest()
    if selection.get("selection_sha256") != expected_selector_digest:
        raise ReleaseError("Runtime component selector digest mismatch.")
    return component_id


def _runtime_components_for_operation(
    manifest: dict[str, Any], *, require_selection: bool = False
) -> list[dict[str, Any]]:
    selected_id = _validate_runtime_selection(manifest, allow_legacy=not require_selection)
    if selected_id is not None:
        return [next(item for item in manifest["components"] if item["id"] == selected_id)]
    if require_selection:
        runtime_components = [item for item in manifest.get("components", []) if item.get("services")]
        if len(runtime_components) == 1 and runtime_components[0].get("apply_supported") is not True:
            raise ReleaseError("Runtime component is unsupported for release apply: " + runtime_components[0]["id"])
        raise ReleaseError("Runtime release requires a sealed --component selection.")
    # Selector-less v1 manifests remain useful for historical read-only verify.
    return [item for item in manifest.get("components", []) if item.get("services")]


def _selected_runtime_component(manifest: dict[str, Any]) -> dict[str, Any]:
    selected_id = _validate_runtime_selection(manifest)
    if selected_id is None:
        raise ReleaseError("Operation requires a sealed runtime component selection.")
    return next(item for item in manifest["components"] if item["id"] == selected_id)


def _record_digest(record: dict[str, Any], digest_key: str) -> str:
    unsigned = {key: value for key, value in record.items() if key != digest_key}
    return hashlib.sha256(_canonical_json(unsigned)).hexdigest()


def _now_utc() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")


def _decode(data: bytes) -> str:
    return os.fsdecode(data)


class GitRepository:
    """Small, shell-free interface to the Git data used by release planning."""

    def __init__(self, root: Path, runner: Any | None = None) -> None:
        self.root = root.resolve()
        self.runner = runner or subprocess.run

    def _run(self, args: list[str]) -> bytes:
        completed = self.runner(
            ["git", *args],
            cwd=self.root,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            check=False,
        )
        if completed.returncode:
            detail = _decode(completed.stderr).strip()
            raise ReleaseError(f"git {' '.join(args)} failed: {detail}")
        return completed.stdout

    def resolve_commit(self, revision: str) -> str:
        if not revision or "\x00" in revision:
            raise ReleaseError("A non-empty Git revision is required.")
        resolved = _decode(self._run(["rev-parse", "--verify", "--end-of-options", f"{revision}^{{commit}}"])).strip()
        if not COMMIT_RE.fullmatch(resolved):
            raise ReleaseError(f"Git returned an invalid commit id for {revision!r}.")
        return resolved

    def head(self) -> str:
        return self.resolve_commit("HEAD")

    def changed_paths(self, base: str, commit: str) -> list[tuple[str, str]]:
        raw = self._run(["diff", "--no-ext-diff", "--no-renames", "--name-status", "-z", base, commit, "--"])
        fields = raw.split(b"\0")
        if fields and fields[-1] == b"":
            fields.pop()
        changes: list[tuple[str, str]] = []
        index = 0
        while index < len(fields):
            status = _decode(fields[index])
            index += 1
            if index >= len(fields) or len(status) != 1 or status not in {"A", "M", "D", "T"}:
                raise ReleaseError("Git returned an unsupported change record.")
            path = _validate_relative_path(_decode(fields[index]))
            index += 1
            changes.append((status, path))
        return sorted(changes, key=lambda entry: entry[1])

    def dirty_paths(self) -> set[str]:
        paths: set[str] = set()
        commands = (
            ["diff", "--name-only", "-z"],
            ["diff", "--cached", "--name-only", "-z"],
            ["ls-files", "--others", "--exclude-standard", "-z"],
        )
        for command in commands:
            raw = self._run(command)
            paths.update(_validate_relative_path(_decode(item)) for item in raw.split(b"\0") if item)
        return paths

    def file_at(self, commit: str, path: str) -> tuple[str, bytes] | None:
        path = _validate_relative_path(path)
        raw = self._run(["ls-tree", "-r", "-z", "--full-tree", commit, "--", path])
        for record in raw.split(b"\0"):
            if not record:
                continue
            try:
                metadata, entry_path = record.split(b"\t", 1)
                mode, object_type, object_id = metadata.decode("ascii").split()
            except (ValueError, UnicodeDecodeError) as error:
                raise ReleaseError(f"Malformed Git tree entry for {path}: {error}") from error
            if _decode(entry_path) != path:
                continue
            if object_type != "blob" or mode not in {"100644", "100755"}:
                raise ReleaseError(f"Refusing non-regular Git artifact: {path} (mode {mode})")
            contents = self._run(["cat-file", "blob", object_id])
            return mode, contents
        return None


def _file_record(git: GitRepository, commit: str, path: str, change: str) -> dict[str, Any]:
    entry = git.file_at(commit, path)
    if change == "D":
        if entry is not None:
            raise ReleaseError(f"Git reports {path} deleted, but it exists at the candidate commit.")
        return {"path": path, "change": change, "mode": None, "sha256": None}
    if entry is None:
        raise ReleaseError(f"Changed file is absent from candidate commit: {path}")
    mode, contents = entry
    return {
        "path": path,
        "change": change,
        "mode": mode,
        "sha256": hashlib.sha256(contents).hexdigest(),
    }


def _artifact_record(git: GitRepository, commit: str, path: str) -> dict[str, Any]:
    entry = git.file_at(commit, path)
    if entry is None:
        raise ReleaseError(f"Required migration artifact is missing at {commit[:12]}: {path}")
    mode, contents = entry
    return {"path": path, "mode": mode, "sha256": hashlib.sha256(contents).hexdigest()}


def _body_without_docstring(function: ast.FunctionDef | ast.AsyncFunctionDef) -> list[ast.stmt]:
    body = function.body
    if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
        if isinstance(body[0].value.value, str):
            return body[1:]
    return body


def _ast_dump(node: ast.AST) -> str:
    return ast.dump(node, annotate_fields=True, include_attributes=False)


def _expected_function_body(source: str) -> list[ast.stmt]:
    module = ast.parse(source)
    function = module.body[0]
    assert isinstance(function, ast.FunctionDef)
    return function.body


_EXPECTED_ENCODER_BODY = _expected_function_body(
    """
def expected(commands=INIT_COMMANDS):
    encoded = bytearray(FIRMWARE_MAGIC)
    encoded.append(FIRMWARE_VERSION)
    for command, parameters in commands:
        if not 0 <= command <= 0xFF:
            raise ValueError(f"command byte out of range: {command}")
        if len(parameters) > 0xFF:
            raise ValueError("a command cannot have more than 255 parameters")
        encoded.extend((command, len(parameters)))
        encoded.extend(parameters)
    if len(encoded) == len(FIRMWARE_MAGIC) + 1:
        raise ValueError("at least one panel command is required")
    return bytes(encoded)
"""
)
_EXPECTED_BUILD_INIT_BODY = _expected_function_body(
    """
def expected(path):
    payload = encode_firmware()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    try:
        temporary.write_bytes(payload)
        os.chmod(temporary, 0o644)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)
"""
)
_EXPECTED_BUILD_INIT_BRANCH = ast.parse(
    """
if args.command == "build-init":
    build_init_file(args.output)
    print(f"Wrote {len(encode_firmware())} bytes of ST7789 initialization firmware to {args.output}")
    return 0
"""
).body[0]


def firmware_bytes_from_source(source: bytes) -> bytes:
    """Derive the binary without executing candidate release code."""
    try:
        module = ast.parse(source.decode("utf-8"))
    except (UnicodeDecodeError, SyntaxError) as error:
        raise ReleaseError(f"Cannot parse committed TFT source: {error}") from error

    assignments: dict[str, ast.expr] = {}
    functions: dict[str, ast.FunctionDef | ast.AsyncFunctionDef] = {}
    for node in module.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name):
                    assignments[target.id] = node.value
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.value is not None:
            assignments[node.target.id] = node.value
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            functions[node.name] = node

    try:
        magic = ast.literal_eval(assignments["FIRMWARE_MAGIC"])
        version = ast.literal_eval(assignments["FIRMWARE_VERSION"])
        commands = ast.literal_eval(assignments["INIT_COMMANDS"])
        encoder = functions["encode_firmware"]
        builder = functions["build_init_file"]
    except (KeyError, ValueError, TypeError) as error:
        raise ReleaseError("Committed TFT source does not expose the expected static firmware inputs.") from error

    if not isinstance(magic, bytes) or not isinstance(version, int) or not 0 <= version <= 255:
        raise ReleaseError("Committed TFT firmware header has an unsupported shape.")
    if not isinstance(commands, (tuple, list)) or not commands:
        raise ReleaseError("Committed TFT init command table is empty or malformed.")
    if len(encoder.args.args) != 1 or encoder.args.args[0].arg != "commands":
        raise ReleaseError("Committed TFT firmware encoder signature changed; release adapter review is required.")
    if len(encoder.args.defaults) != 1 or not isinstance(encoder.args.defaults[0], ast.Name):
        raise ReleaseError("Committed TFT firmware encoder default changed; release adapter review is required.")
    if encoder.args.defaults[0].id != "INIT_COMMANDS":
        raise ReleaseError("Committed TFT firmware encoder default changed; release adapter review is required.")
    if _ast_dump(ast.Module(body=_body_without_docstring(encoder), type_ignores=[])) != _ast_dump(
        ast.Module(body=_EXPECTED_ENCODER_BODY, type_ignores=[])
    ):
        raise ReleaseError("Committed TFT firmware encoder changed; release adapter review is required.")
    if _ast_dump(ast.Module(body=_body_without_docstring(builder), type_ignores=[])) != _ast_dump(
        ast.Module(body=_EXPECTED_BUILD_INIT_BODY, type_ignores=[])
    ):
        raise ReleaseError("Committed TFT firmware file writer changed; release adapter review is required.")

    main = functions.get("main")
    if main is None or not any(_ast_dump(node) == _ast_dump(_EXPECTED_BUILD_INIT_BRANCH) for node in ast.walk(main)):
        raise ReleaseError("Committed TFT build-init entry point changed; release adapter review is required.")

    encoded = bytearray(magic)
    encoded.append(version)
    for command, parameters in commands:
        if not isinstance(command, int) or not isinstance(parameters, bytes):
            raise ReleaseError("Committed TFT init command table contains a malformed entry.")
        if not 0 <= command <= 0xFF or len(parameters) > 0xFF:
            raise ReleaseError("Committed TFT init command is outside the supported byte range.")
        encoded.extend((command, len(parameters)))
        encoded.extend(parameters)
    if len(encoded) == len(magic) + 1:
        raise ReleaseError("Committed TFT init command table is empty.")
    return bytes(encoded)


def _component_supported(
    component_id: str,
    commit: str,
    head_at_plan: str,
    changed: list[dict[str, Any]],
    artifacts: list[dict[str, Any]],
    deployer: dict[str, Any] | None,
    firmware_hash: str | None,
    adapter_engine_record: dict[str, Any] | None = None,
    *,
    expected_current_renderer_sha256: str | None = None,
    expected_current_unit_sha256: str | None = None,
    allow_historical_camera_engine: bool = False,
    is_pure_move: Callable[[str], bool] = lambda _path: False,
) -> tuple[bool, list[str]]:
    spec = COMPONENTS[component_id]
    reasons: list[str] = []

    def closure_changes() -> set[str]:
        """Changed paths that can alter deployed bytes: registered deletions and byte-identical moves do not."""
        return {
            item["path"]
            for item in changed
            if item["path"] not in RETIRED_PATH_COMPONENTS
            and not (item["change"] == "A" and is_pure_move(item["path"]))
        }

    if not spec["supported"]:
        reasons.append(spec["reason"])
    if component_id == "legacy-tft-migration":
        if commit != head_at_plan:
            reasons.append("The dedicated migration deployer reads the checked-out HEAD; candidate must be HEAD.")
        if deployer is None:
            reasons.append("The dedicated migration deployer is absent from the selected commit.")
        elif deployer["sha256"] != APPROVED_MIGRATION_DEPLOYER_SHA256:
            reasons.append("The dedicated migration deployer hash is not in the reviewed allowlist.")
        elif deployer["mode"] != "100755":
            reasons.append("The dedicated migration deployer is not executable in the selected commit.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The migration deployer does not support deleting runtime artifacts.")
        if len(artifacts) != len(MIGRATION_ARTIFACTS) or any(item.get("sha256") is None for item in artifacts):
            reasons.append("The complete five-file migration artifact set is unavailable.")
        if firmware_hash is None:
            reasons.append("A deterministic generated firmware hash could not be established.")
    elif component_id == "fan-control":
        if commit != head_at_plan:
            reasons.append("The fan-control adapter reads checked-out HEAD; candidate must be HEAD.")
        if (
            deployer is None
            or deployer.get("path") != FAN_CONTROL_DEPLOYER
            or deployer.get("sha256") != APPROVED_FAN_CONTROL_DEPLOYER_SHA256
            or deployer.get("mode") != "100755"
        ):
            reasons.append("The shared fan-control release wrapper is absent or does not match its pinned hash.")
        if (
            adapter_engine_record is None
            or adapter_engine_record.get("path") != FAN_CONTROL_ENGINE
            or adapter_engine_record.get("sha256") != APPROVED_FAN_CONTROL_ENGINE_SHA256
            or adapter_engine_record.get("mode") != "100644"
        ):
            reasons.append("The shared fan-control release engine is absent or does not match its pinned hash.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The shared fan-control adapter does not support deleting runtime artifacts.")
        if [item.get("path") for item in artifacts] != list(FAN_CONTROL_ARTIFACTS) or any(
            item.get("sha256") is None for item in artifacts
        ):
            reasons.append("The exact shared fan-control artifact closure is unavailable.")
        changed_paths = closure_changes()
        if not changed_paths.issubset(set(FAN_CONTROL_ARTIFACTS) | {FAN_CONTROL_DEPLOYER}):
            reasons.append("The fan-control release contains paths outside its reviewed runtime closure.")
    elif component_id == "tailnet-panel":
        if commit != head_at_plan:
            reasons.append("The tailnet panel deployer reads the checked-out HEAD; candidate must be HEAD.")
        if deployer is None:
            reasons.append("The dedicated Lyra panel deployer is absent from the selected commit.")
        elif deployer["sha256"] != APPROVED_TAILNET_PANEL_DEPLOYER_SHA256:
            reasons.append("The Lyra panel deployer hash is not in the reviewed allowlist.")
        elif deployer["mode"] != "100755":
            reasons.append("The Lyra panel deployer is not executable in the selected commit.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The Lyra panel deployer does not support deleting runtime artifacts.")
        if len(artifacts) != len(TAILNET_PANEL_ARTIFACTS) or any(item.get("sha256") is None for item in artifacts):
            reasons.append("The complete Lyra panel artifact set is unavailable.")
    elif component_id == "imu-observer":
        if commit != head_at_plan:
            reasons.append("The IMU observer deploy adapter reads the checked-out HEAD; candidate must be HEAD.")
        if deployer is None:
            reasons.append("The dedicated IMU observer release wrapper is absent from the selected commit.")
        elif deployer["path"] != IMU_OBSERVER_DEPLOYER or deployer["sha256"] != APPROVED_IMU_OBSERVER_DEPLOYER_SHA256:
            reasons.append("The dedicated IMU observer release wrapper hash is not in the reviewed allowlist.")
        elif deployer["mode"] != "100755":
            reasons.append("The dedicated IMU observer release wrapper is not executable in the selected commit.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The IMU observer release adapter does not support deleting runtime artifacts.")
        if len(artifacts) != len(IMU_OBSERVER_ARTIFACTS) or any(item.get("sha256") is None for item in artifacts):
            reasons.append("The complete seven-file IMU observer artifact set is unavailable.")
        changed_paths = closure_changes()
        if not changed_paths.issubset(set(IMU_OBSERVER_ARTIFACTS) | {IMU_OBSERVER_DEPLOYER}):
            reasons.append("The IMU observer release contains paths outside its reviewed runtime closure.")
    elif component_id == "tft-status-deployer":
        if commit != head_at_plan:
            reasons.append("The TFT status adapter reads the checked-out HEAD; candidate must be HEAD.")
        if deployer is None or deployer.get("path") != TFT_STATUS_DEPLOYER:
            reasons.append("The dedicated TFT status release adapter is absent from the selected commit.")
        elif deployer.get("sha256") != APPROVED_TFT_STATUS_DEPLOYER_SHA256:
            reasons.append("The dedicated TFT status release adapter hash is not in the reviewed allowlist.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The TFT status release adapter does not support deleting runtime artifacts.")
        if len(artifacts) != len(TFT_STATUS_ARTIFACTS) or any(item.get("sha256") is None for item in artifacts):
            reasons.append("The complete TFT renderer release artifact set is unavailable.")
        changed_paths = closure_changes()
        if not changed_paths.issubset(set(TFT_STATUS_ARTIFACTS)):
            reasons.append("The TFT status release contains paths outside its reviewed runtime closure.")
        if expected_current_renderer_sha256 is None:
            reasons.append("The source-base renderer hash required for a safe in-place update is unavailable.")
        if expected_current_unit_sha256 is None:
            reasons.append("The source-base TFT unit hash required for a safe in-place update is unavailable.")
    elif component_id == "gimbal-control-runtime":
        if commit != head_at_plan:
            reasons.append("The control-runtime release adapter reads the checked-out HEAD; candidate must be HEAD.")
        if (
            deployer is None
            or deployer.get("path") != CONTROL_RUNTIME_DEPLOYER
            or deployer.get("sha256") != APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256
            or deployer.get("mode") != "100755"
        ):
            reasons.append("The control-runtime release wrapper is absent or does not match its pinned hash.")
        if (
            adapter_engine_record is None
            or adapter_engine_record.get("path") != CONTROL_RUNTIME_ENGINE
            or adapter_engine_record.get("sha256") != APPROVED_CONTROL_RUNTIME_ENGINE_SHA256
            or adapter_engine_record.get("mode") != "100644"
        ):
            reasons.append("The control-runtime release engine is absent or does not match its pinned hash.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_CONTROL_RUNTIME_PATHS for item in changed):
            reasons.append("The control-runtime release adapter does not support deleting runtime artifacts.")
        if [item.get("path") for item in artifacts] != list(CONTROL_RUNTIME_ARTIFACTS) or any(
            item.get("sha256") is None for item in artifacts
        ):
            reasons.append("The exact monolithic control-runtime artifact set is unavailable.")
        changed_paths = {item["path"] for item in changed}
        if not changed_paths.issubset(set(CONTROL_RUNTIME_ARTIFACTS) | RETIRED_CONTROL_RUNTIME_PATHS):
            reasons.append("The control-runtime release contains paths outside its reviewed monolithic runtime closure.")
    elif component_id == "camera-stream":
        if commit != head_at_plan:
            reasons.append("The camera-stream adapter reads the checked-out HEAD; candidate must be HEAD.")
        if (
            deployer is None
            or deployer.get("path") != CAMERA_STREAM_DEPLOYER
            or deployer.get("sha256") != APPROVED_CAMERA_STREAM_DEPLOYER_SHA256
            or deployer.get("mode") != "100755"
        ):
            reasons.append("The camera-stream release wrapper is absent or does not match its pinned hash.")
        if (
            adapter_engine_record is None
            or adapter_engine_record.get("path") != CAMERA_STREAM_ENGINE
            or (
                not allow_historical_camera_engine
                and adapter_engine_record.get("sha256") != APPROVED_CAMERA_STREAM_ENGINE_SHA256
            )
            or adapter_engine_record.get("mode") != "100644"
        ):
            reasons.append("The camera-stream release engine is absent or does not match its approved source.")
        if any(item["change"] == "D" and item["path"] not in RETIRED_PATH_COMPONENTS for item in changed):
            reasons.append("The camera-stream adapter does not support deleting runtime artifacts.")
        if [item.get("path") for item in artifacts] != list(CAMERA_STREAM_ARTIFACTS) or any(
            item.get("sha256") is None for item in artifacts
        ):
            reasons.append("The exact camera unit and MediaMTX configuration artifact set is unavailable.")
        changed_paths = closure_changes()
        allowed_paths = set(CAMERA_STREAM_ARTIFACTS) | {CAMERA_STREAM_DEPLOYER, CAMERA_STREAM_ENGINE}
        if not changed_paths.issubset(allowed_paths):
            reasons.append("The camera-stream release contains paths outside its reviewed runtime closure.")
    return not reasons, reasons


def _pure_move_checker(
    git: GitRepository, base: str, commit: str, changes: list[tuple[str, str]]
) -> Callable[[str], bool]:
    """Return a predicate for added paths whose bytes equal a registered retired path at the base.

    A restructuring shows up as a delete of the old path plus an add of the new one; when the bytes are
    unchanged nothing deployable changed, so it must not trip a component's runtime-closure check.
    """
    retired = [path for status, path in changes if status == "D" and path in RETIRED_PATH_COMPONENTS]
    base_digests: set[str] = set()
    loaded = False

    def is_pure_move(path: str) -> bool:
        nonlocal loaded
        if not retired:
            return False
        if not loaded:
            for old_path in retired:
                entry = git.file_at(base, old_path)
                if entry is not None:
                    base_digests.add(hashlib.sha256(entry[1]).hexdigest())
            loaded = True
        entry = git.file_at(commit, path)
        return entry is not None and hashlib.sha256(entry[1]).hexdigest() in base_digests

    return is_pure_move


def build_manifest(
    root: Path,
    base_revision: str,
    commit_revision: str = "HEAD",
    *,
    allow_non_head: bool = False,
    check_dirty: bool = True,
    created_at_utc: str | None = None,
    head_at_plan: str | None = None,
    git: GitRepository | None = None,
    allow_historical_camera_engine: bool = False,
    selected_component: str | None = None,
) -> dict[str, Any]:
    root = root.resolve()
    if root.name != REPOSITORY_NAME:
        try:
            project = tomllib.loads((root / "pyproject.toml").read_text(encoding="utf-8")).get("project")
        except (OSError, tomllib.TOMLDecodeError) as error:
            raise ReleaseError(f"Expected project {REPOSITORY_NAME}; repository identity is unavailable.") from error
        if not isinstance(project, dict) or project.get("name") != REPOSITORY_NAME:
            actual = project.get("name") if isinstance(project, dict) else None
            raise ReleaseError(f"Expected project {REPOSITORY_NAME}, found {actual or root.name}.")
    validate_component_map()
    git = git or GitRepository(root)
    base = git.resolve_commit(base_revision)
    commit = git.resolve_commit(commit_revision)
    current_head = head_at_plan or git.head()
    if not head_at_plan and commit != current_head and not allow_non_head:
        raise ReleaseError(
            f"Candidate {commit[:12]} is not HEAD {current_head[:12]}; use --allow-non-head for a read-only plan."
        )

    changes = sorted(git.changed_paths(base, commit), key=lambda entry: entry[1])
    changed_records = [_file_record(git, commit, path, status) for status, path in changes]
    pure_move_checker = _pure_move_checker(git, base, commit, changes)
    path_components: dict[str, str] = {record["path"]: component_for_path(record["path"]) for record in changed_records}
    component_ids = sorted(set(path_components.values()))
    for record in changed_records:
        component_id = path_components[record["path"]]
        spec = COMPONENTS[component_id]
        record["component_id"] = component_id
        record["host"] = spec["host"]
        record["service_actions"] = [dict(service) for service in spec["services"]]
    dirty = git.dirty_paths() if check_dirty else set()
    candidate_paths = {record["path"] for record in changed_records}
    dirty_candidates = sorted(candidate_paths.intersection(dirty))
    if dirty_candidates:
        raise ReleaseError("Dirty candidate path(s): " + ", ".join(dirty_candidates))

    component_records: list[dict[str, Any]] = []
    for component_id in component_ids:
        spec = COMPONENTS[component_id]
        component_changes = [record for record in changed_records if path_components[record["path"]] == component_id]
        artifact_records: list[dict[str, Any]] = []
        deployer_record: dict[str, Any] | None = None
        adapter_engine_record: dict[str, Any] | None = None
        firmware_hash: str | None = None
        expected_current_renderer_sha256: str | None = None
        expected_current_unit_sha256: str | None = None
        refusal_reasons: list[str] = []

        if component_id == "legacy-tft-migration":
            closure = set(spec["artifact_paths"]) | {spec["deployer"]}
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                rendered = ", ".join(dirty_closure)
                raise ReleaseError(f"Dirty candidate or migration artifact path(s): {rendered}")
            for path in MIGRATION_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, MIGRATION_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": MIGRATION_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
            source = git.file_at(commit, "tools/gimbal_tft_display.py")
            if source is not None:
                firmware = firmware_bytes_from_source(source[1])
                firmware_hash = hashlib.sha256(firmware).hexdigest()
            if firmware_hash is not None:
                artifact_records.append(
                    {
                        "path": GENERATED_FIRMWARE_PATH,
                        "mode": "generated",
                        "sha256": firmware_hash,
                        "derived_from": "tools/gimbal_tft_display.py",
                    }
                )
        elif component_id == "fan-control":
            closure = set(FAN_CONTROL_ARTIFACTS) | {FAN_CONTROL_DEPLOYER}
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                raise ReleaseError("Dirty candidate or shared fan-control artifact path(s): " + ", ".join(dirty_closure))
            for path in FAN_CONTROL_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, FAN_CONTROL_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": FAN_CONTROL_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
            engine_file = git.file_at(commit, FAN_CONTROL_ENGINE)
            if engine_file is not None:
                mode, content = engine_file
                adapter_engine_record = {
                    "path": FAN_CONTROL_ENGINE,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
        elif component_id == "tailnet-panel":
            closure = set(TAILNET_PANEL_ARTIFACTS) | {TAILNET_PANEL_DEPLOYER}
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                rendered = ", ".join(dirty_closure)
                raise ReleaseError(f"Dirty candidate or Lyra panel artifact path(s): {rendered}")
            for path in TAILNET_PANEL_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, TAILNET_PANEL_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": TAILNET_PANEL_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
        elif component_id == "imu-observer":
            closure = set(IMU_OBSERVER_ARTIFACTS) | {IMU_OBSERVER_DEPLOYER}
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                raise ReleaseError("Dirty candidate or IMU observer artifact path(s): " + ", ".join(dirty_closure))
            for path in IMU_OBSERVER_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, IMU_OBSERVER_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": IMU_OBSERVER_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
        elif component_id == "tft-status-deployer":
            closure = set(TFT_STATUS_ARTIFACTS)
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                raise ReleaseError("Dirty candidate or TFT status artifact path(s): " + ", ".join(dirty_closure))
            for path in TFT_STATUS_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, TFT_STATUS_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": TFT_STATUS_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
            base_renderer = git.file_at(base, "tools/gimbal_tft_display.py")
            if base_renderer is not None:
                expected_current_renderer_sha256 = hashlib.sha256(base_renderer[1]).hexdigest()
            base_unit = git.file_at(base, "deploy/units/pan-tilt-gimbal-tft-display.service")
            if base_unit is not None:
                expected_current_unit_sha256 = hashlib.sha256(base_unit[1]).hexdigest()
        elif component_id == "gimbal-control-runtime":
            closure = set(CONTROL_RUNTIME_ARTIFACTS)
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                raise ReleaseError("Dirty candidate or control-runtime artifact path(s): " + ", ".join(dirty_closure))
            for path in CONTROL_RUNTIME_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, CONTROL_RUNTIME_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": CONTROL_RUNTIME_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
            engine_file = git.file_at(commit, CONTROL_RUNTIME_ENGINE)
            if engine_file is not None:
                mode, content = engine_file
                adapter_engine_record = {
                    "path": CONTROL_RUNTIME_ENGINE,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
        elif component_id == "camera-stream":
            closure = set(CAMERA_STREAM_ARTIFACTS) | {CAMERA_STREAM_DEPLOYER, CAMERA_STREAM_ENGINE}
            dirty_closure = sorted(dirty.intersection(candidate_paths | closure))
            if dirty_closure:
                raise ReleaseError("Dirty candidate or camera-stream artifact path(s): " + ", ".join(dirty_closure))
            for path in CAMERA_STREAM_ARTIFACTS:
                artifact_records.append(_artifact_record(git, commit, path))
            deployer_file = git.file_at(commit, CAMERA_STREAM_DEPLOYER)
            if deployer_file is not None:
                mode, content = deployer_file
                deployer_record = {
                    "path": CAMERA_STREAM_DEPLOYER,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }
            engine_file = git.file_at(commit, CAMERA_STREAM_ENGINE)
            if engine_file is not None:
                mode, content = engine_file
                adapter_engine_record = {
                    "path": CAMERA_STREAM_ENGINE,
                    "mode": mode,
                    "sha256": hashlib.sha256(content).hexdigest(),
                }

        supported, refusal_reasons = _component_supported(
            component_id,
            commit,
            current_head,
            component_changes,
            artifact_records[: len(MIGRATION_ARTIFACTS)]
            if component_id == "legacy-tft-migration"
            else artifact_records,
            deployer_record,
            firmware_hash,
            adapter_engine_record,
            expected_current_renderer_sha256=expected_current_renderer_sha256,
            expected_current_unit_sha256=expected_current_unit_sha256,
            allow_historical_camera_engine=allow_historical_camera_engine,
            is_pure_move=pure_move_checker,
        )
        service_actions = [dict(item) for item in spec["services"]]
        component_record = {
                "id": component_id,
                "description": spec["description"],
                "host": spec["host"],
                "target": spec["target"],
                "changed_paths": [item["path"] for item in component_changes],
                "services": service_actions,
                "ancillary_service_effects": [
                    dict(effect) for effect in COMPONENT_ANCILLARY_SERVICE_EFFECTS[component_id]
                ],
                "restart_set": [
                    {"host": item["host"], "unit": item["unit"]}
                    for item in service_actions
                    if item["action"] in {"restart", "start", "enable-and-start"}
                ],
                "deployer": deployer_record,
                "expected_current_renderer_sha256": expected_current_renderer_sha256,
                "expected_current_unit_sha256": expected_current_unit_sha256,
                "transfer_artifacts": artifact_records
                if component_id in {"legacy-tft-migration", "gimbal-control-runtime", "tailnet-panel", "imu-observer", "camera-stream", "fan-control", "tft-status-deployer"}
                else [],
                "apply_supported": supported,
                "refusal_reasons": refusal_reasons,
                "introduced_by": spec.get("introduced_by"),
            }
        if component_id in {"gimbal-control-runtime", "camera-stream", "fan-control"}:
            component_record["adapter_engine"] = adapter_engine_record
        component_records.append(component_record)

    runtime_components = [item for item in component_records if item["services"]]
    if selected_component is not None:
        matching = [item for item in runtime_components if item["id"] == selected_component]
        if not matching:
            if selected_component not in COMPONENTS:
                raise ReleaseError(f"Unknown runtime component selection: {selected_component}")
            raise ReleaseError(f"Selected runtime component is not changed in this candidate: {selected_component}")
        if matching[0]["apply_supported"] is not True:
            raise ReleaseError("Selected runtime component is unsupported for release apply: " + selected_component)
        selected_id = selected_component
    elif len(runtime_components) == 1 and runtime_components[0]["apply_supported"] is True:
        # Keep the common single-component workflow concise. Mixed runtime
        # changes require an explicit selector so the intended service owner is
        # never inferred from manifest ordering.
        selected_id = runtime_components[0]["id"]
    else:
        selected_id = None

    manifest = {
        "schema": MANIFEST_SCHEMA,
        "repository": REPOSITORY_NAME,
        "base_commit": base,
        "commit": commit,
        "head_at_plan": current_head,
        "non_head_override": commit != current_head,
        "created_at_utc": created_at_utc or _now_utc(),
        "changed_files": changed_records,
        "components": component_records,
        "runtime_selection": _runtime_selection_record(component_records, selected_id),
        "restart_set": sorted(
            {(item["host"], item["unit"]) for component in component_records for item in component["restart_set"]}
        ),
    }
    manifest["restart_set"] = [{"host": host, "unit": unit} for host, unit in manifest["restart_set"]]
    return _seal_manifest(manifest)


def _read_json(path: Path, label: str) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ReleaseError(f"Cannot read {label} {path}: {error}") from error
    if not isinstance(value, dict):
        raise ReleaseError(f"{label} must contain a JSON object.")
    return value


def load_manifest(path: Path) -> dict[str, Any]:
    manifest = _read_json(path, "manifest")
    if manifest.get("schema") != MANIFEST_SCHEMA:
        raise ReleaseError("Unsupported release manifest schema.")
    supplied = manifest.get("manifest_sha256")
    if not isinstance(supplied, str) or not SHA256_RE.fullmatch(supplied):
        raise ReleaseError("Manifest has no valid SHA-256 seal.")
    if _manifest_digest(manifest) != supplied:
        raise ReleaseError("Manifest SHA-256 mismatch; refusing modified manifest.")
    return manifest


def revalidate_manifest(
    root: Path,
    manifest: dict[str, Any],
    *,
    check_dirty: bool,
    git: GitRepository | None = None,
    for_verify: bool = False,
) -> None:
    if manifest.get("schema") != MANIFEST_SCHEMA or manifest.get("repository") != REPOSITORY_NAME:
        raise ReleaseError("Manifest repository or schema is not recognized.")
    supplied_digest = manifest.get("manifest_sha256")
    if not isinstance(supplied_digest, str) or _manifest_digest(manifest) != supplied_digest:
        raise ReleaseError("Manifest SHA-256 mismatch; refusing modified manifest.")
    _validate_runtime_selection(manifest, allow_legacy=for_verify)
    base = manifest.get("base_commit")
    commit = manifest.get("commit")
    head_at_plan = manifest.get("head_at_plan")
    if not all(isinstance(value, str) and COMMIT_RE.fullmatch(value) for value in (base, commit, head_at_plan)):
        raise ReleaseError("Manifest has invalid Git commit identities.")
    created = manifest.get("created_at_utc")
    if not isinstance(created, str):
        raise ReleaseError("Manifest has no creation time.")
    if for_verify:
        _validate_manifest_against_pinned_git(root, manifest, git=git)
        return
    try:
        expected = build_manifest(
            root,
            base,
            commit,
            allow_non_head=True,
            check_dirty=check_dirty,
            created_at_utc=created,
            head_at_plan=head_at_plan,
            git=git,
            allow_historical_camera_engine=for_verify,
            selected_component=(
                manifest.get("runtime_selection", {}).get("component_id")
                if isinstance(manifest.get("runtime_selection"), dict)
                else None
            ),
        )
    except ReleaseError as error:
        raise ReleaseError("Manifest paths, hashes, component mapping, or service set no longer match Git.") from error
    if expected != manifest:
        # Older sealed v1 manifests predate explicit selection. Preserve their
        # read-only verification path; preflight/apply separately require a
        # current manifest with the sealed selection record.
        legacy_expected = dict(expected)
        legacy_expected.pop("runtime_selection", None)
        legacy_expected["manifest_sha256"] = _manifest_digest(legacy_expected)
        if manifest.get("runtime_selection") is not None or legacy_expected != manifest:
            raise ReleaseError("Manifest paths, hashes, component mapping, or service set no longer match Git.")


def _validate_manifest_against_pinned_git(
    root: Path, manifest: dict[str, Any], *, git: GitRepository | None = None
) -> None:
    """Validate a read-only receipt without reclassifying paths using today's map."""
    git = git or GitRepository(root)
    base = git.resolve_commit(str(manifest["base_commit"]))
    commit = git.resolve_commit(str(manifest["commit"]))
    actual_changes = sorted(git.changed_paths(base, commit), key=lambda entry: entry[1])
    records = manifest.get("changed_files")
    if not isinstance(records, list) or [(item.get("change"), item.get("path")) for item in records if isinstance(item, dict)] != actual_changes:
        raise ReleaseError("Manifest changed paths do not match its pinned Git commits.")
    record_by_path = {item["path"]: item for item in records if isinstance(item, dict) and isinstance(item.get("path"), str)}
    if len(record_by_path) != len(records):
        raise ReleaseError("Manifest contains duplicate or malformed changed-file records.")
    for status, path in actual_changes:
        expected_record = _file_record(git, commit, path, status)
        supplied = record_by_path[path]
        if any(supplied.get(key) != expected_record.get(key) for key in ("change", "mode", "sha256")):
            raise ReleaseError(f"Manifest content hash does not match its pinned commit: {path}")
    components = manifest.get("components")
    if not isinstance(components, list):
        raise ReleaseError("Manifest has no component list.")
    component_ids: set[str] = set()
    assigned_paths: set[str] = set()
    restart_pairs: set[tuple[str, str]] = set()
    for component in components:
        if not isinstance(component, dict) or component.get("id") not in COMPONENTS:
            raise ReleaseError("Manifest contains an unknown component.")
        component_id = component["id"]
        if component_id in component_ids:
            raise ReleaseError("Manifest contains a duplicate component.")
        component_ids.add(component_id)
        changed_paths = component.get("changed_paths")
        if not isinstance(changed_paths, list):
            raise ReleaseError("Manifest component has malformed changed paths.")
        for path in changed_paths:
            record = record_by_path.get(path)
            if record is None or record.get("component_id") != component_id or path in assigned_paths:
                raise ReleaseError("Manifest component path assignments are inconsistent.")
            assigned_paths.add(path)
        spec = COMPONENTS[component_id]
        if component.get("services") != spec["services"]:
            raise ReleaseError("Manifest service actions differ from the read-only allowlist.")
        expected_ancillary_effects = COMPONENT_ANCILLARY_SERVICE_EFFECTS[component_id]
        if "runtime_selection" in manifest or "ancillary_service_effects" in component:
            if component.get("ancillary_service_effects") != expected_ancillary_effects:
                raise ReleaseError("Manifest ancillary service effects differ from the read-only allowlist.")
        for service in component["services"]:
            if service["action"] in {"restart", "start", "enable-and-start"}:
                restart_pairs.add((service["host"], service["unit"]))
        for artifact in component.get("transfer_artifacts", []):
            if not isinstance(artifact, dict):
                raise ReleaseError("Manifest has a malformed artifact record.")
            path = artifact.get("path")
            if path == GENERATED_FIRMWARE_PATH and component_id == "legacy-tft-migration":
                source = git.file_at(commit, "tools/gimbal_tft_display.py")
                actual_hash = hashlib.sha256(firmware_bytes_from_source(source[1])).hexdigest() if source else None
            else:
                entry = git.file_at(commit, path) if isinstance(path, str) else None
                actual_hash = hashlib.sha256(entry[1]).hexdigest() if entry else None
                if entry and artifact.get("mode") != entry[0]:
                    raise ReleaseError(f"Manifest artifact mode differs from its pinned commit: {path}")
            if actual_hash is None or artifact.get("sha256") != actual_hash:
                raise ReleaseError(f"Manifest artifact hash differs from its pinned commit: {path}")
        for key in ("deployer", "adapter_engine"):
            artifact = component.get(key)
            if artifact is None:
                continue
            if not isinstance(artifact, dict) or not isinstance(artifact.get("path"), str):
                raise ReleaseError(f"Manifest has a malformed {key} record.")
            entry = git.file_at(commit, artifact["path"])
            if entry is None or artifact.get("mode") != entry[0] or artifact.get("sha256") != hashlib.sha256(entry[1]).hexdigest():
                raise ReleaseError(f"Manifest {key} hash differs from its pinned commit.")
    if assigned_paths != set(record_by_path):
        raise ReleaseError("Manifest changed-file records are not fully assigned to components.")
    _validate_runtime_selection(manifest, allow_legacy=True)
    expected_restart = [{"host": host, "unit": unit} for host, unit in sorted(restart_pairs)]
    if manifest.get("restart_set") != expected_restart:
        raise ReleaseError("Manifest restart set differs from its component services.")


def _load_preflight(path: Path, manifest: dict[str, Any], *, now: datetime | None = None) -> dict[str, Any]:
    preflight = _read_json(path, "preflight receipt")
    if preflight.get("schema") != PREFLIGHT_SCHEMA:
        raise ReleaseError("Unsupported preflight receipt schema.")
    if preflight.get("manifest_sha256") != manifest["manifest_sha256"]:
        raise ReleaseError("Preflight receipt is for a different release manifest.")
    selected_id = _validate_runtime_selection(manifest)
    if selected_id is None:
        raise ReleaseError("Preflight receipt does not match the sealed runtime component selection.")
    selected_component = _selected_runtime_component(manifest)
    if (
        preflight.get("component_id") != selected_id
        or preflight.get("selection_sha256") != manifest["runtime_selection"]["selection_sha256"]
        or preflight.get("ancillary_service_effects") != selected_component["ancillary_service_effects"]
    ):
        raise ReleaseError("Preflight receipt does not match the sealed runtime component selection.")
    supplied_digest = preflight.get("preflight_sha256")
    if not isinstance(supplied_digest, str) or _record_digest(preflight, "preflight_sha256") != supplied_digest:
        raise ReleaseError("Preflight receipt integrity check failed.")
    if preflight.get("host") != LYRA_HOST or preflight.get("target") != LYRA_TARGET:
        raise ReleaseError("Preflight receipt host does not match the allowlisted Lyra target.")
    if preflight.get("passed") is not True:
        raise ReleaseError("Preflight did not pass.")
    try:
        created = datetime.fromisoformat(str(preflight["created_at_utc"]).replace("Z", "+00:00"))
    except (KeyError, ValueError) as error:
        raise ReleaseError("Preflight receipt has an invalid timestamp.") from error
    current = now or datetime.now(timezone.utc)
    if created.tzinfo is None or created > current + timedelta(seconds=30) or current - created > MAX_PREFLIGHT_AGE:
        raise ReleaseError("Preflight receipt is stale or from the future.")
    checks = preflight.get("checks")
    component_id = preflight.get("component_id")
    expected_checks = {
        "legacy-tft-migration": MIGRATION_PREFLIGHT_CHECKS,
        "gimbal-control-runtime": CONTROL_RUNTIME_PREFLIGHT_CHECKS,
        "fan-control": FAN_CONTROL_PREFLIGHT_CHECKS,
        "tailnet-panel": TAILNET_PANEL_PREFLIGHT_CHECKS,
        "imu-observer": IMU_OBSERVER_PREFLIGHT_CHECKS,
        "tft-status-deployer": TFT_STATUS_PREFLIGHT_CHECKS,
        "camera-stream": CAMERA_STREAM_PREFLIGHT_CHECKS,
    }.get(component_id)
    if (
        expected_checks is None
        or not isinstance(checks, dict)
        or set(checks) != expected_checks
        or not all(value is True for value in checks.values())
    ):
        raise ReleaseError("Preflight receipt is missing a required passing check.")
    return preflight


def _migration_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "legacy-tft-migration"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one legacy TFT migration component.")
    return matches[0]


def _tailnet_panel_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "tailnet-panel"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one Lyra tailnet-panel component.")
    return matches[0]


def _fan_control_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "fan-control"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one shared fan-control component.")
    return matches[0]


def _imu_observer_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "imu-observer"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one IMU observer component.")
    return matches[0]


def _tft_status_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "tft-status-deployer"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one TFT status component.")
    return matches[0]


def _camera_stream_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [component for component in manifest["components"] if component["id"] == "camera-stream"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one camera-stream component.")
    return matches[0]


def _control_runtime_component(manifest: dict[str, Any]) -> dict[str, Any]:
    matches = [item for item in manifest["components"] if item["id"] == "gimbal-control-runtime"]
    if len(matches) != 1:
        raise ReleaseError("This operation requires exactly one gimbal-control-runtime component.")
    return matches[0]


def _release_id(component: dict[str, Any], commit: str) -> str:
    files = {item["path"]: item["sha256"] for item in component["transfer_artifacts"]}
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    if component.get("id") == "legacy-tft-migration":
        if set(files) != set(MIGRATION_ARTIFACTS) | {GENERATED_FIRMWARE_PATH}:
            raise ReleaseError("Migration transfer set differs from the reviewed exact artifact list.")
        paths = (*MIGRATION_ARTIFACTS, GENERATED_FIRMWARE_PATH)
    elif component.get("id") == "fan-control":
        if set(files) != set(FAN_CONTROL_ARTIFACTS):
            raise ReleaseError("Fan-control transfer set differs from the reviewed exact artifact list.")
        paths = FAN_CONTROL_ARTIFACTS
    elif component.get("id") == "tailnet-panel":
        if set(files) != set(TAILNET_PANEL_ARTIFACTS):
            raise ReleaseError("Lyra panel transfer set differs from the reviewed exact artifact list.")
        paths = TAILNET_PANEL_ARTIFACTS
    elif component.get("id") == "imu-observer":
        if set(files) != set(IMU_OBSERVER_ARTIFACTS):
            raise ReleaseError("IMU observer transfer set differs from the reviewed exact artifact list.")
        paths = IMU_OBSERVER_ARTIFACTS
    elif component.get("id") == "tft-status-deployer":
        if set(files) != set(TFT_STATUS_ARTIFACTS):
            raise ReleaseError("TFT status transfer set differs from the reviewed exact artifact list.")
        previous_hash = component.get("expected_current_renderer_sha256")
        if not isinstance(previous_hash, str) or not SHA256_RE.fullmatch(previous_hash):
            raise ReleaseError("TFT status manifest has no valid source-base renderer hash.")
        previous_unit_hash = component.get("expected_current_unit_sha256")
        if not isinstance(previous_unit_hash, str) or not SHA256_RE.fullmatch(previous_unit_hash):
            raise ReleaseError("TFT status manifest has no valid source-base unit hash.")
        paths = TFT_STATUS_ARTIFACTS
        digest.update(f"expected_current_renderer_sha256={previous_hash}\n".encode())
        digest.update(f"expected_current_unit_sha256={previous_unit_hash}\n".encode())
    elif component.get("id") == "gimbal-control-runtime":
        if set(files) != set(CONTROL_RUNTIME_ARTIFACTS):
            raise ReleaseError("Control-runtime transfer set differs from the reviewed exact artifact list.")
        paths = CONTROL_RUNTIME_ARTIFACTS
    elif component.get("id") == "camera-stream":
        if set(files) != set(CAMERA_STREAM_ARTIFACTS):
            raise ReleaseError("Camera-stream transfer set differs from the reviewed exact artifact list.")
        paths = CAMERA_STREAM_ARTIFACTS
    else:
        raise ReleaseError("No release identity algorithm is registered for this component.")
    for path in paths:
        digest.update(f"{path}={files[path]}\n".encode())
    return digest.hexdigest()


def _migration_backup_status(
    backup_value: object,
    receipt: object,
    expected_release: str,
    inspect_path: Any,
    *,
    backup_root: str = "/var/backups/pan-tilt-gimbal-tft-migrations",
) -> dict[str, Any]:
    """Verify every TFT migration snapshot required for rollback and recovery.

    ``inspect_path`` returns ``{"kind": "directory"}`` for a real directory,
    or ``{"kind": "file", "nlink": 1, "sha256": ...}`` for a regular,
    single-link file. It is injected so the same decision logic is tested on
    local fixtures and executed remotely with privileged read-only inspection.
    """
    checks: dict[str, bool] = {"backup_directory": False}
    if (
        not isinstance(backup_value, str)
        or not isinstance(receipt, dict)
        or not isinstance(expected_release, str)
        or re.fullmatch(r"[0-9a-f]{64}", expected_release) is None
    ):
        return {"passed": False, "checks": checks}
    match = re.fullmatch(
        re.escape(backup_root) + r"/([0-9]{8}T[0-9]{6}Z)-" + re.escape(expected_release[:12]),
        backup_value,
    )
    if not match:
        return {"passed": False, "checks": checks}

    backup_path = Path(backup_value)
    directory_info = inspect_path(backup_path, False)
    checks["backup_directory"] = isinstance(directory_info, dict) and directory_info.get("kind") == "directory"

    expected_files = {
        "config.txt": receipt.get("boot_config_before_sha256"),
        "cmdline.txt": receipt.get("cmdline_before_sha256"),
        "rollback-gimbal-config.txt": receipt.get("boot_config_runtime_sha256"),
        "rollback-gimbal-cmdline.txt": receipt.get("cmdline_runtime_sha256"),
        "p900-tft-display": "b2a80f23fc1aa97d7ab1a772fbf87bffe4813aab84a2b34b0b4e7cb1d1bf3a6a",
        "p900-tft-backlight-on": "e4f6d43851c2be9982b401c8d92f3856de72dde165ff693da79dad535c1c63b1",
        "p900-tft-display.service": "05933c82c2c075b01d39040e5a69b3bbf8bbcfc676b8e6e7d29ebb6fcbd2cb7d",
        "p900-tft-backlight.service": "e9d421a5aa4d89bf623dea4d25df1f453ed3eb22dabc35979accf1c734219a4b",
        "p900-st7789.bin": "faf4ba533f3ca481ee95e20e7074a0724399d662948191cc1815f044fb0b5255",
        "p900-st7789.txt": "4489e646e7d6d4df9fb0d57176d052c2bb1513d1356f2063e2d5bd7f52ae7052",
    }
    console_keys = (
        "framebuffer_console_binding_before",
        "framebuffer_console_backup_sha256",
        "framebuffer_console_path",
        "framebuffer_console_binding_after",
    )
    console_present = tuple(key in receipt for key in console_keys)
    if any(console_present) and not all(console_present):
        checks["framebuffer_console_receipt_schema"] = False
        return {"passed": False, "checks": checks, "backup_dir": None}
    if all(console_present):
        if (
            not isinstance(receipt["framebuffer_console_binding_before"], str)
            or receipt["framebuffer_console_binding_before"] not in {"0", "1"}
            or not isinstance(receipt["framebuffer_console_binding_after"], str)
            or receipt["framebuffer_console_binding_after"] not in {"0", "1"}
            or not isinstance(receipt["framebuffer_console_path"], str)
            or re.fullmatch(r"/sys/class/vtconsole/vtcon[0-9]+", receipt["framebuffer_console_path"]) is None
        ):
            checks["framebuffer_console_receipt_schema"] = False
            return {"passed": False, "checks": checks, "backup_dir": None}
        expected_files["framebuffer-console.txt"] = receipt["framebuffer_console_backup_sha256"]
    for name, expected_hash in expected_files.items():
        valid_expected_hash = (
            isinstance(expected_hash, str) and re.fullmatch(r"[0-9a-f]{64}", expected_hash) is not None
        )
        info = inspect_path(backup_path / name, True) if checks["backup_directory"] and valid_expected_hash else None
        checks[name] = (
            isinstance(info, dict)
            and info.get("kind") == "file"
            and info.get("nlink") == 1
            and info.get("sha256") == expected_hash
        )
    return {
        "passed": all(checks.values()),
        "checks": checks,
        "backup_dir": backup_value if all(checks.values()) else None,
    }


def _inspect_migration_backup_path(path: Path, include_hash: bool) -> dict[str, Any]:
    """Inspect a migration snapshot without following or trusting its leaf path."""
    try:
        info = os.lstat(path)
    except OSError:
        return {"kind": "missing"}
    if stat.S_ISDIR(info.st_mode):
        return {"kind": "directory"}
    if not stat.S_ISREG(info.st_mode):
        return {"kind": "other"}

    result: dict[str, Any] = {"kind": "file", "nlink": info.st_nlink}
    if not include_hash or info.st_nlink != 1:
        return result

    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    try:
        descriptor = os.open(path, flags)
    except OSError:
        return {"kind": "other"}
    try:
        opened = os.fstat(descriptor)
        if (
            not stat.S_ISREG(opened.st_mode)
            or opened.st_nlink != 1
            or opened.st_dev != info.st_dev
            or opened.st_ino != info.st_ino
        ):
            return {"kind": "other"}
        digest = hashlib.sha256()
        while chunk := os.read(descriptor, 1024 * 1024):
            digest.update(chunk)
        result["sha256"] = digest.hexdigest()
    finally:
        os.close(descriptor)
    return result


def _remote_script() -> bytes:
    script = b"""#!/bin/bash
set -euo pipefail
mode=$1
expected_release=$2
shift 2
exec /usr/bin/python3 - \"$mode\" \"$expected_release\" \"$@\" <<'PY'
import fcntl
import hashlib
import json
import os
from pathlib import Path
import pwd
import re
import subprocess
import stat
import sys
from typing import Any

mode, expected_release, *units = sys.argv[1:]
TARGET_MODEL = \"Raspberry Pi 4 Model B\"
LOCK = Path(\"/run/lock/pan-tilt-gimbal-tft-operation.lock\")
STATUS = Path(\"/run/pan-tilt-gimbal-tft-display/status.json\")
RECEIPT = Path(\"/var/lib/pan-tilt-gimbal/releases/tft-migration-\" + expected_release + \".json\")

def command(args):
    return subprocess.run(args, capture_output=True, text=True, check=False)

BACKUP_PATH_INSPECTOR = r'''import hashlib, json, os, stat, sys
from pathlib import Path
from typing import Any
# MIGRATION_BACKUP_INSPECTOR_SOURCE
path = Path(sys.argv[1])
result = _inspect_migration_backup_path(path, sys.argv[2] == \"hash\")
print(json.dumps(result, separators=(\",\", \":\")))'''

def inspect_backup_path(path, include_hash):
    result = command([
        \"sudo\", \"-n\", \"/usr/bin/python3\", \"-c\", BACKUP_PATH_INSPECTOR,
        str(path), \"hash\" if include_hash else \"metadata\",
    ])
    if result.returncode != 0:
        return None
    try:
        value = json.loads(result.stdout)
    except (TypeError, json.JSONDecodeError):
        return None
    return value if isinstance(value, dict) else None

# MIGRATION_BACKUP_STATUS_SOURCE

def value(args):
    result = command(args)
    return result.stdout.strip() if result.returncode == 0 else \"\"

def unit_state(unit):
    return {
        \"active\": value([\"systemctl\", \"show\", unit, \"-p\", \"ActiveState\", \"--value\"]),
        \"enabled\": value([\"systemctl\", \"show\", unit, \"-p\", \"UnitFileState\", \"--value\"]),
        \"pid\": value([\"systemctl\", \"show\", unit, \"-p\", \"MainPID\", \"--value\"]),
    }

def pid_release_identity(pid):
    if not pid.isdigit() or pid == \"0\":
        return None
    try:
        entries = Path(\"/proc\", pid, \"environ\").read_bytes().split(b\"\\0\")
    except OSError:
        return None
    for entry in entries:
        name, separator, value = entry.partition(b\"=\")
        if separator and name == b\"GIMBAL_RELEASE_ID\":
            decoded = value.decode(\"utf-8\", \"replace\")
            return decoded or None
    return None

def lock_is_clear():
    try:
        lock_stat = LOCK.lstat()
    except FileNotFoundError:
        return True
    except OSError:
        return False
    try:
        operator_gid = pwd.getpwnam("chenliangyu").pw_gid
    except KeyError:
        return False
    if (
        not stat.S_ISREG(lock_stat.st_mode)
        or lock_stat.st_nlink != 1
        or lock_stat.st_uid != 0
        or lock_stat.st_gid != operator_gid
        or stat.S_IMODE(lock_stat.st_mode) != 0o660
    ):
        return False
    candidates = {
        f\"{os.major(lock_stat.st_dev):02x}:{os.minor(lock_stat.st_dev):02x}:{lock_stat.st_ino}\",
        f\"{os.major(lock_stat.st_dev):02x}:{os.minor(lock_stat.st_dev):02x}:{lock_stat.st_ino:x}\",
    }
    try:
        lines = Path(\"/proc/locks\").read_text(encoding=\"ascii\").splitlines()
    except OSError:
        return False
    return not any(\"FLOCK\" in line and any(candidate in line.split() for candidate in candidates) for line in lines)

def migration_preflight():
    model_path = Path(\"/proc/device-tree/model\")
    try:
        model = model_path.read_bytes().decode(\"utf-8\", \"replace\").replace(\"\\0\", \"\").strip()
    except OSError:
        model = \"\"
    config = Path(\"/boot/firmware/config.txt\")
    try:
        config_lines = config.read_text(encoding=\"utf-8\").splitlines()
    except OSError:
        config_lines = []
    cmdline = Path(\"/boot/firmware/cmdline.txt\")
    try:
        cmdline_lines = cmdline.read_text(encoding=\"utf-8\").splitlines()
    except OSError:
        cmdline_lines = []
    cursor_arg = \"vt.global_cursor_default=0\"
    if len(cmdline_lines) == 1 and cmdline_lines[0].strip():
        cursor_line = cmdline_lines[0]
        cursor_legacy_shape = True
    elif len(cmdline_lines) == 2 and cmdline_lines[0].strip() and cmdline_lines[1].strip() == cursor_arg:
        cursor_line = cmdline_lines[0]
        cursor_legacy_shape = True
    else:
        cursor_line = \"\"
        cursor_legacy_shape = False
    cursor_values = re.findall(r\"vt[.]global_cursor_default=\\S+\", cursor_line)
    cmdline_cursor_setting_safe = cursor_legacy_shape and len(cursor_values) <= 1 and all(
        value == cursor_arg for value in cursor_values
    )
    fbcon_arg = \"fbcon=map:1\"
    fbcon_values = re.findall(r\"fbcon=\\S+\", cursor_line)
    cmdline_fbcon_setting_safe = cursor_legacy_shape and len(fbcon_values) <= 1 and all(
        value == fbcon_arg for value in fbcon_values
    )
    framebuffer_vtcons = []
    try:
        for vtcon in sorted(Path(\"/sys/class/vtconsole\").glob(\"vtcon*\")):
            try:
                if \"frame buffer device\" in (vtcon / \"name\").read_text(encoding=\"ascii\").lower():
                    framebuffer_vtcons.append(vtcon)
            except OSError:
                framebuffer_vtcons.append(vtcon)
    except OSError:
        framebuffer_vtcons = []
    framebuffer_console_binding = None
    framebuffer_console_path = None
    try:
        if len(framebuffer_vtcons) == 1:
            framebuffer_console_path = framebuffer_vtcons[0]
            binding = (framebuffer_console_path / \"bind\").read_text(encoding=\"ascii\").strip()
            if binding in {\"0\", \"1\"}:
                framebuffer_console_binding = binding
    except (OSError, UnicodeDecodeError):
        framebuffer_console_binding = None
    try:
        framebuffer_entries = [
            line.strip() for line in Path("/proc/fb").read_text(encoding="ascii").splitlines() if line.strip()
        ]
        framebuffer_device = os.path.realpath("/sys/class/graphics/fb0/device")
        framebuffer_topology_single_tft_fb0 = (
            len(framebuffer_entries) == 1
            and re.fullmatch(r"0\\s+.+", framebuffer_entries[0]) is not None
            and "/spi0.0/" in f"{framebuffer_device.rstrip('/')}/"
        )
    except (OSError, UnicodeDecodeError):
        framebuffer_topology_single_tft_fb0 = False
    gpio17 = value([\"sudo\", \"-n\", \"pinctrl\", \"get\", \"17\"])
    try:
        panel_uevent = Path(\"/sys/bus/spi/devices/spi0.0/uevent\").read_text(encoding=\"utf-8\")
    except OSError:
        panel_uevent = \"\"
    panel_values = dict(
        line.split(\"=\", 1) for line in panel_uevent.splitlines() if \"=\" in line
    )
    panel_compatible = panel_values.get(\"OF_COMPATIBLE_0\", \"unknown\")
    driver = os.path.basename(os.path.realpath(\"/sys/bus/spi/devices/spi0.0/driver\"))
    services = {
        name: unit_state(name)
        for name in (
            \"p900-tft-display.service\",
            \"p900-tft-backlight.service\",
            \"pan-tilt-gimbal-api.service\",
            \"pan-tilt-gimbal-imu-observer.service\",
            \"pan-tilt-gimbal-tft-display.service\",
            \"pan-tilt-gimbal-tft-backlight.service\",
        )
    }
    new_paths = (
        Path(\"/usr/local/sbin/pan-tilt-gimbal-tft-display\"),
        Path(\"/etc/systemd/system/pan-tilt-gimbal-tft-display.service\"),
        Path(\"/usr/local/sbin/pan-tilt-gimbal-tft-backlight-on\"),
        Path(\"/etc/systemd/system/pan-tilt-gimbal-tft-backlight.service\"),
        Path(\"/lib/firmware/gimbal-st7789.bin\"),
        Path(\"/boot/firmware/gimbal-st7789.txt\"),
        Path(\"/etc/systemd/system/pan-tilt-gimbal-tft-display.service.d\"),
        Path(\"/etc/systemd/system/pan-tilt-gimbal-tft-display.service.d/95-release.conf\"),
    )
    old_display_enabled = services[\"p900-tft-display.service\"][\"enabled\"] == \"enabled\"
    old_backlight_enabled = services[\"p900-tft-backlight.service\"][\"enabled\"] == \"enabled\"
    old_display_active = services[\"p900-tft-display.service\"][\"active\"] == \"active\"
    old_backlight_active = services[\"p900-tft-backlight.service\"][\"active\"] == \"active\"
    checks = {
        \"host_is_lyra\": os.uname().nodename.split(\".\")[0] == \"Lyra\",
        \"target_is_pi4\": TARGET_MODEL in model,
        \"legacy_renderer_active_and_enabled\": old_display_active and old_display_enabled,
        \"legacy_backlight_active_and_enabled\": old_backlight_active and old_backlight_enabled,
        \"gimbal_api_active\": services[\"pan-tilt-gimbal-api.service\"][\"active\"] == \"active\",
        \"imu_observer_active\": services[\"pan-tilt-gimbal-imu-observer.service\"][\"active\"] == \"active\",
        \"new_tft_paths_unowned\": not any(path.exists() or path.is_symlink() for path in new_paths),
        \"legacy_boot_include_exact\": config_lines.count(\"include p900-st7789.txt\") == 1
            and not any(re.match(r\"^\\s*include\\s+.*gimbal-st7789\", line) for line in config_lines),
        \"cmdline_cursor_setting_safe\": cmdline_cursor_setting_safe,
        \"cmdline_fbcon_setting_safe\": cmdline_fbcon_setting_safe,
        \"framebuffer_console_identified\": framebuffer_console_binding in {\"0\", \"1\"},
        \"framebuffer_console_bind_sysfs_writable\": (
            framebuffer_console_path is not None
            and command([\"sudo\", \"-n\", \"/usr/bin/test\", \"-w\", str(framebuffer_console_path / \"bind\")]).returncode == 0
        ),
        \"framebuffer_topology_single_tft_fb0\": framebuffer_topology_single_tft_fb0,
        \"legacy_runtime_panel_and_driver_present\": panel_compatible == \"p900-st7789\"
            and panel_values.get(\"OF_COMPATIBLE_1\") == \"panel-mipi-dbi-spi\"
            and driver == \"panel-mipi-dbi-spi\",
        \"gpio17_output_state_readable\": \"GPIO17 = output\" in gpio17
            and (\"| hi\" in gpio17 or \"| lo\" in gpio17),
        \"migration_lock_clear\": lock_is_clear(),
        \"privileged_read_checks_available\": command([\"sudo\", \"-n\", \"true\"]).returncode == 0,
    }
    exp_state = value([\"systemctl\", \"show\", \"pan-tilt-sine-exp-api.service\", \"-p\", \"ActiveState\", \"--value\"])
    exp_pid = value([\"systemctl\", \"show\", \"pan-tilt-sine-exp-api.service\", \"-p\", \"MainPID\", \"--value\"])
    return {
        \"passed\": all(checks.values()),
        \"checks\": checks,
        \"services\": services,
        \"gpio17_observed\": gpio17,
        \"framebuffer_console\": {
            \"path\": str(framebuffer_console_path) if framebuffer_console_path is not None else \"unknown\",
            \"bound_before\": framebuffer_console_binding,
            \"will_unbind_during_apply\": framebuffer_console_binding == \"1\",
        },
        \"runtime_panel_compatible\": panel_compatible,
        \"temporary_experiment_observed\": {\"state\": exp_state or \"unknown\", \"pid\": exp_pid or \"unknown\"},
        \"release_identity\": \"unknown\",
        \"release_identity_source\": None,
    }

def migration_verify():
    services = {
        name: unit_state(name)
        for name in (
            \"p900-tft-display.service\",
            \"p900-tft-backlight.service\",
            \"pan-tilt-gimbal-tft-display.service\",
            \"pan-tilt-gimbal-tft-backlight.service\",
        )
    }
    pid = services[\"pan-tilt-gimbal-tft-display.service\"][\"pid\"]
    process_release = pid_release_identity(pid)
    try:
        status = json.loads(STATUS.read_text(encoding=\"utf-8\"))
    except (OSError, json.JSONDecodeError):
        status = {}
    display_value = status.get(\"display\") if isinstance(status, dict) else None
    display = display_value if isinstance(display_value, dict) else {}
    source_errors = status.get(\"source_errors\") if isinstance(status, dict) else None
    runtime_release = status.get(\"runtime_release\") if isinstance(status, dict) else None
    reported_status_id = runtime_release.get(\"release_id\") if isinstance(runtime_release, dict) else None
    identity_consistent = None if reported_status_id is None else reported_status_id == process_release
    receipt_result = command([\"sudo\", \"-n\", \"cat\", str(RECEIPT)])
    try:
        receipt_value = json.loads(receipt_result.stdout) if receipt_result.returncode == 0 else {}
    except (UnicodeDecodeError, json.JSONDecodeError):
        receipt_value = {}
    receipt = receipt_value if isinstance(receipt_value, dict) else {}
    backup_dir = receipt.get(\"backup_dir\")
    backup_status = _migration_backup_status(
        backup_dir, receipt, expected_release, inspect_backup_path
    )
    backup_dir_exists = backup_status.get(\"passed\") is True
    try:
        panel_uevent = Path(\"/sys/bus/spi/devices/spi0.0/uevent\").read_text(encoding=\"utf-8\")
    except OSError:
        panel_uevent = \"\"
    panel_values = dict(
        line.split(\"=\", 1) for line in panel_uevent.splitlines() if \"=\" in line
    )
    panel_compatible = panel_values.get(\"OF_COMPATIBLE_0\", \"unknown\")
    panel_driver = os.path.basename(os.path.realpath(\"/sys/bus/spi/devices/spi0.0/driver\"))
    try:
        boot_config_lines = Path(\"/boot/firmware/config.txt\").read_text(encoding=\"utf-8\").splitlines()
    except OSError:
        boot_config_lines = []
    boot_overlay_configured = boot_config_lines.count(\"include gimbal-st7789.txt\") == 1 and not any(
        re.match(r\"^\\s*include\\s+.*p900-st7789\", line) for line in boot_config_lines
    )
    framebuffer_vtcons = []
    try:
        framebuffer_vtcons = [
            path for path in sorted(Path(\"/sys/class/vtconsole\").glob(\"vtcon*\"))
            if \"frame buffer device\" in (path / \"name\").read_text(encoding=\"ascii\").lower()
        ]
        framebuffer_console_binding = (
            (framebuffer_vtcons[0] / \"bind\").read_text(encoding=\"ascii\").strip()
            if len(framebuffer_vtcons) == 1 else \"unknown\"
        )
    except (OSError, UnicodeDecodeError):
        framebuffer_console_binding = \"unknown\"
    console_receipt_keys = (
        \"framebuffer_console_binding_before\",
        \"framebuffer_console_backup_sha256\",
        \"framebuffer_console_path\",
        \"framebuffer_console_binding_after\",
    )
    console_receipt_presence = tuple(key in receipt for key in console_receipt_keys)
    console_receipt_compatible = (
        not any(console_receipt_presence)
        or (
            all(console_receipt_presence)
            and receipt.get(\"framebuffer_console_binding_after\") == \"0\"
            and backup_status.get(\"checks\", {}).get(\"framebuffer-console.txt\") is True
        )
    )
    checks = {
        \"new_display_active_and_enabled\": services[\"pan-tilt-gimbal-tft-display.service\"][\"active\"] == \"active\"
            and services[\"pan-tilt-gimbal-tft-display.service\"][\"enabled\"] == \"enabled\",
        \"new_backlight_active_and_enabled\": services[\"pan-tilt-gimbal-tft-backlight.service\"][\"active\"] == \"active\"
            and services[\"pan-tilt-gimbal-tft-backlight.service\"][\"enabled\"] == \"enabled\",
        \"legacy_tft_services_retired\": services[\"p900-tft-display.service\"][\"active\"] == \"inactive\"
            and services[\"p900-tft-display.service\"][\"enabled\"] == \"disabled"
            and services[\"p900-tft-backlight.service\"][\"active\"] == \"inactive\"
            and services[\"p900-tft-backlight.service\"][\"enabled\"] == \"disabled\",
        \"renderer_reports_fresh_frame\": display.get(\"state\") == \"rendered\"
            and (display.get(\"width\"), display.get(\"height\")) == (240, 320)
            and isinstance(display.get(\"render_count\"), int) and display[\"render_count\"] >= 1,
        \"renderer_process_reports_expected_release\": process_release == expected_release,
        \"status_and_process_identity_agree\": identity_consistent is not False,
        \"migration_receipt_matches_release\": receipt.get(\"release_id\") == expected_release
            and receipt.get(\"runtime_verified\") is True
            and receipt.get(\"migration_state\") == \"runtime_verified\"
            and console_receipt_compatible
            and receipt.get(\"reboot_performed\") is False,
        \"framebuffer_console_unbound\": len(framebuffer_vtcons) == 1
            and framebuffer_console_binding == \"0\",
        \"rollback_backup_present\": backup_dir_exists,
        \"runtime_sources_healthy\": isinstance(source_errors, dict)
            and all(key in source_errors and source_errors[key] is None for key in (\"api\", \"fan\")),
        \"runtime_panel_driver_bound\": panel_compatible in {\"p900-st7789\", \"gimbal-st7789\"}
            and panel_values.get(\"OF_COMPATIBLE_1\") == \"panel-mipi-dbi-spi\"
            and panel_driver == \"panel-mipi-dbi-spi\",
        \"boot_overlay_configured\": boot_overlay_configured,
    }
    return {
        \"passed\": all(checks.values()),
        \"checks\": checks,
        \"services\": services,
        \"running_release_identity\": process_release or \"unknown\",
        \"running_release_identity_source\": f\"/proc/{pid}/environ:GIMBAL_RELEASE_ID\" if process_release else None,
        \"process_id\": pid or \"unknown\",
        \"status_release_id_cross_check\": reported_status_id or \"unknown\",
        \"runtime_panel_compatible\": panel_compatible,
        \"framebuffer_console\": {
            \"binding\": framebuffer_console_binding,
            \"path\": str(framebuffer_vtcons[0]) if len(framebuffer_vtcons) == 1 else \"unknown\",
        },
        \"boot_persistence_verified\": panel_compatible == \"gimbal-st7789\" and boot_overlay_configured,
        \"rollback_backup_checks\": backup_status.get(\"checks\", {}),
        \"backup_dir\": backup_dir if backup_dir_exists else None,
        \"rollback_supported\": receipt.get(\"release_id\") == expected_release
            and receipt.get(\"runtime_verified\") is True
            and receipt.get(\"migration_state\") == \"runtime_verified\"
            and receipt.get(\"reboot_performed\") is False
            and backup_status.get(\"passed\") is True,
    }

if mode == \"preflight\":
    result = migration_preflight()
elif mode == \"verify\":
    result = migration_verify()
elif mode == \"snapshot\":
    result = {
        \"passed\": True,
        \"services\": {unit: unit_state(unit) for unit in units},
        \"running_release_identity\": {
            unit: (
                pid_release_identity(unit_state(unit)[\"pid\"]) or \"unknown\"
            )
            for unit in units
        },
    }
else:
    result = {\"passed\": False, \"error\": \"unknown remote operation\"}
print(json.dumps(result, sort_keys=True, separators=(\",\", \":\")))
PY
"""
    inspector_marker = b"# MIGRATION_BACKUP_INSPECTOR_SOURCE"
    status_marker = b"# MIGRATION_BACKUP_STATUS_SOURCE"
    if script.count(inspector_marker) != 1 or script.count(status_marker) != 1:
        raise ReleaseError("Remote verifier is missing its tested backup-validation hooks.")
    script = script.replace(
        inspector_marker,
        inspect.getsource(_inspect_migration_backup_path).encode("utf-8"),
    )
    return script.replace(status_marker, inspect.getsource(_migration_backup_status).encode("utf-8"))


def _run_remote(target: str, mode: str, expected_release: str, units: list[str] | None = None) -> dict[str, Any]:
    if target != LYRA_TARGET or mode not in {"preflight", "verify", "snapshot"}:
        raise ReleaseError("Remote operation is outside the exact host or mode allowlist.")
    if (mode in {"preflight", "verify"} and not SHA256_RE.fullmatch(expected_release)) or (
        mode == "snapshot" and expected_release != ""
    ):
        raise ReleaseError("Remote operation has an invalid release identity argument.")
    units = units or []
    if any(
        unit not in REMOTE_UNIT_ALLOWLIST or not re.fullmatch(r"[a-z0-9][a-z0-9@_.-]*\.(?:service|timer)", unit)
        for unit in units
    ):
        raise ReleaseError("Remote request contains an unknown or unsafe systemd unit.")
    completed = subprocess.run(
        [
            "ssh",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=8",
            target,
            "bash",
            "-s",
            "--",
            mode,
            expected_release,
            *units,
        ],
        input=_remote_script(),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    if completed.returncode:
        detail = _decode(completed.stderr).strip()
        raise ReleaseError(f"Read-only Lyra query failed: {detail or 'SSH returned a non-zero status'}.")
    try:
        result = json.loads(completed.stdout.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ReleaseError("Lyra returned malformed release status JSON.") from error
    if not isinstance(result, dict):
        raise ReleaseError("Lyra release status must be a JSON object.")
    return result


def _preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "legacy-tft-migration",
        "passed": remote.get("passed") is True
        and set(checks) == MIGRATION_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "services": remote.get("services", {}),
        "gpio17_observed": remote.get("gpio17_observed", "unknown"),
        "runtime_panel_compatible": remote.get("runtime_panel_compatible", "unknown"),
        "temporary_experiment_observed": remote.get("temporary_experiment_observed", {}),
        "running_release_identity": "unknown",
        "running_release_identity_source": None,
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _tailnet_panel_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra panel preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "tailnet-panel",
        "passed": remote.get("passed") is True
        and set(checks) == TAILNET_PANEL_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "state": remote.get("state", {}),
        "tailnet_url": remote.get("tailnet_url"),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _imu_observer_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra IMU observer preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "imu-observer",
        "passed": remote.get("passed") is True
        and set(checks) == IMU_OBSERVER_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "state": remote.get("state", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _tft_status_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra TFT status preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "tft-status-deployer",
        "passed": remote.get("passed") is True
        and set(checks) == TFT_STATUS_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "state": remote.get("state", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _camera_stream_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra camera-stream preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "camera-stream",
        "passed": remote.get("passed") is True
        and set(checks) == CAMERA_STREAM_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "state": remote.get("state", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _control_runtime_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra control-runtime preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "gimbal-control-runtime",
        "passed": remote.get("passed") is True
        and set(checks) == CONTROL_RUNTIME_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "evidence": remote.get("evidence", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _fan_control_preflight_receipt(manifest: dict[str, Any], remote: dict[str, Any]) -> dict[str, Any]:
    checks = remote.get("checks")
    if not isinstance(checks, dict):
        raise ReleaseError("Lyra shared fan-control preflight returned no checks.")
    receipt = {
        "schema": PREFLIGHT_SCHEMA,
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "ancillary_service_effects": _selected_runtime_component(manifest)["ancillary_service_effects"],
        "created_at_utc": _now_utc(),
        "host": LYRA_HOST,
        "target": LYRA_TARGET,
        "component_id": "fan-control",
        "passed": remote.get("passed") is True
        and set(checks) == FAN_CONTROL_PREFLIGHT_CHECKS
        and all(value is True for value in checks.values()),
        "checks": checks,
        "evidence": remote.get("evidence", {}),
    }
    receipt["preflight_sha256"] = _record_digest(receipt, "preflight_sha256")
    return receipt


def _run_fan_control_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
    *,
    backup: str | None = None,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify", "rollback"}:
        raise ReleaseError("Unsupported shared fan-control adapter operation.")
    deployer = component.get("deployer")
    engine = component.get("adapter_engine")
    if (
        not isinstance(deployer, dict)
        or deployer.get("path") != FAN_CONTROL_DEPLOYER
        or deployer.get("sha256") != APPROVED_FAN_CONTROL_DEPLOYER_SHA256
        or not isinstance(engine, dict)
        or engine.get("path") != FAN_CONTROL_ENGINE
        or engine.get("sha256") != APPROVED_FAN_CONTROL_ENGINE_SHA256
    ):
        raise ReleaseError("Manifest does not name the reviewed shared fan-control adapter.")
    wrapper_path = root / FAN_CONTROL_DEPLOYER
    engine_path = root / FAN_CONTROL_ENGINE
    if (
        not wrapper_path.is_file()
        or not os.access(wrapper_path, os.X_OK)
        or hashlib.sha256(wrapper_path.read_bytes()).hexdigest() != APPROVED_FAN_CONTROL_DEPLOYER_SHA256
        or not engine_path.is_file()
        or hashlib.sha256(engine_path.read_bytes()).hexdigest() != APPROVED_FAN_CONTROL_ENGINE_SHA256
    ):
        raise ReleaseError("Local shared fan-control adapter files differ from their reviewed hashes.")
    release_id = _release_id(component, commit)
    if mode == "rollback":
        if not backup:
            raise ReleaseError("Shared fan-control rollback requires its receipt-bound backup directory.")
        arguments = ["bash", str(wrapper_path), mode, release_id, "-", "-", backup]
    else:
        pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
        arguments = ["bash", str(wrapper_path), mode, release_id, commit, "-", "-", *pairs]
    try:
        completed = subprocess.run(
            arguments,
            cwd=root,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=180,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        raise ReleaseError(f"Shared fan-control adapter could not complete: {error}") from error
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(f"Shared fan-control adapter returned malformed JSON: {stderr.strip() or stdout.strip()}") from error
    if not isinstance(payload, dict):
        raise ReleaseError("Shared fan-control adapter result must be a JSON object.")
    if completed.returncode not in ({0, 1} if mode in {"preflight", "verify"} else {0}):
        raise ReleaseError("Shared fan-control adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _run_tailnet_panel_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify"}:
        raise ReleaseError("Unsupported Lyra panel adapter operation.")
    deployer = component.get("deployer")
    if (
        not isinstance(deployer, dict)
        or deployer.get("path") != TAILNET_PANEL_DEPLOYER
        or deployer.get("sha256") != APPROVED_TAILNET_PANEL_DEPLOYER_SHA256
    ):
        raise ReleaseError("Manifest does not name the pinned Lyra tailnet-panel deployer.")
    release_id = _release_id(component, commit)
    pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
    completed = subprocess.run(
        ["bash", str(root / TAILNET_PANEL_DEPLOYER), mode, release_id, commit, *pairs],
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(
            f"Lyra panel adapter returned malformed JSON: {stderr.strip() or stdout.strip()}"
        ) from error
    if not isinstance(payload, dict):
        raise ReleaseError("Lyra panel adapter result must be a JSON object.")
    if completed.returncode not in ({0, 1} if mode in {"preflight", "verify"} else {0}):
        raise ReleaseError("Lyra panel adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _run_imu_observer_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
    *,
    backup: str | None = None,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify", "rollback"}:
        raise ReleaseError("Unsupported Lyra IMU observer adapter operation.")
    deployer = component.get("deployer")
    if (
        not isinstance(deployer, dict)
        or deployer.get("path") != IMU_OBSERVER_DEPLOYER
        or deployer.get("sha256") != APPROVED_IMU_OBSERVER_DEPLOYER_SHA256
        or deployer.get("mode") != "100755"
    ):
        raise ReleaseError("Manifest does not name the pinned IMU observer release wrapper.")
    release_id = _release_id(component, commit)
    if mode == "rollback":
        if not backup:
            raise ReleaseError("IMU observer rollback requires its recorded backup directory.")
        command = ["bash", str(root / IMU_OBSERVER_DEPLOYER), mode, release_id, "--backup", backup]
    else:
        pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
        command = ["bash", str(root / IMU_OBSERVER_DEPLOYER), mode, release_id, commit, *pairs]
    completed = subprocess.run(
        command,
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(
            f"Lyra IMU observer adapter returned malformed JSON: {stderr.strip() or stdout.strip()}"
        ) from error
    if not isinstance(payload, dict):
        raise ReleaseError("Lyra IMU observer adapter result must be a JSON object.")
    allowed_exit_codes = {0, 1} if mode in {"preflight", "verify"} else {0}
    if completed.returncode not in allowed_exit_codes:
        raise ReleaseError("Lyra IMU observer adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _run_tft_status_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify"}:
        raise ReleaseError("Unsupported Lyra TFT status adapter operation.")
    deployer = component.get("deployer")
    if (
        not isinstance(deployer, dict)
        or deployer.get("path") != TFT_STATUS_DEPLOYER
        or deployer.get("sha256") != APPROVED_TFT_STATUS_DEPLOYER_SHA256
    ):
        raise ReleaseError("Manifest does not name the pinned Lyra TFT status release adapter.")
    previous_hash = component.get("expected_current_renderer_sha256")
    if not isinstance(previous_hash, str) or not SHA256_RE.fullmatch(previous_hash):
        raise ReleaseError("TFT status manifest has no valid source-base renderer hash.")
    previous_unit_hash = component.get("expected_current_unit_sha256")
    if not isinstance(previous_unit_hash, str) or not SHA256_RE.fullmatch(previous_unit_hash):
        raise ReleaseError("TFT status manifest has no valid source-base unit hash.")
    release_id = _release_id(component, commit)
    pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
    completed = subprocess.run(
        [
            "uv",
            "run",
            "--project",
            str(root),
            "python",
            str(root / TFT_STATUS_DEPLOYER),
            mode,
            release_id,
            commit,
            previous_hash,
            previous_unit_hash,
            *pairs,
        ],
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(
            f"Lyra TFT status adapter returned malformed JSON: {stderr.strip() or stdout.strip()}"
        ) from error
    if not isinstance(payload, dict):
        raise ReleaseError("Lyra TFT status adapter result must be a JSON object.")
    if completed.returncode not in ({0, 1} if mode in {"preflight", "verify"} else {0}):
        raise ReleaseError("Lyra TFT status adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _run_camera_stream_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
    *,
    backup: str | None = None,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify", "rollback"}:
        raise ReleaseError("Unsupported camera-stream adapter operation.")
    deployer = component.get("deployer")
    engine = component.get("adapter_engine")
    for artifact, path, expected_mode, current_hash, label in (
        (deployer, CAMERA_STREAM_DEPLOYER, "100755", APPROVED_CAMERA_STREAM_DEPLOYER_SHA256, "wrapper"),
        (engine, CAMERA_STREAM_ENGINE, "100644", APPROVED_CAMERA_STREAM_ENGINE_SHA256, "engine"),
    ):
        if (
            not isinstance(artifact, dict)
            or artifact.get("path") != path
            or artifact.get("mode") != expected_mode
            or not isinstance(artifact.get("sha256"), str)
        ):
            raise ReleaseError(f"Manifest does not name a valid camera-stream release {label}.")
        if artifact["sha256"] != current_hash:
            if mode != "verify":
                raise ReleaseError(f"Manifest does not name the pinned camera-stream release {label}.")
            historical = GitRepository(root).file_at(commit, path)
            if (
                historical is None
                or historical[0] != expected_mode
                or hashlib.sha256(historical[1]).hexdigest() != artifact["sha256"]
            ):
                raise ReleaseError(f"Manifest camera-stream release {label} does not match its source commit.")
    wrapper_path = root / CAMERA_STREAM_DEPLOYER
    engine_path = root / CAMERA_STREAM_ENGINE
    if (
        hashlib.sha256(wrapper_path.read_bytes()).hexdigest() != APPROVED_CAMERA_STREAM_DEPLOYER_SHA256
        or hashlib.sha256(engine_path.read_bytes()).hexdigest() != APPROVED_CAMERA_STREAM_ENGINE_SHA256
    ):
        raise ReleaseError("Local camera-stream release adapter files differ from their reviewed hashes.")
    release_id = _release_id(component, commit)
    if mode == "rollback":
        if not backup:
            raise ReleaseError("Camera-stream rollback requires its recorded backup directory.")
        command = ["bash", str(wrapper_path), mode, release_id, "--backup", backup]
    else:
        pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
        command = ["bash", str(wrapper_path), mode, release_id, commit, *pairs]
    completed = subprocess.run(
        command,
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(
            f"Camera-stream adapter returned malformed JSON: {stderr.strip() or stdout.strip()}"
        ) from error
    if not isinstance(payload, dict):
        raise ReleaseError("Camera-stream adapter result must be a JSON object.")
    allowed_exit_codes = {0, 1} if mode in {"preflight", "verify"} else {0}
    if completed.returncode not in allowed_exit_codes:
        raise ReleaseError("Camera-stream adapter failed: " + str(payload.get("error") or stderr.strip()))
    return payload


def _run_control_runtime_adapter(
    root: Path,
    mode: str,
    component: dict[str, Any],
    commit: str,
    *,
    release_id_override: str | None = None,
) -> dict[str, Any]:
    if mode not in {"preflight", "apply", "verify", "recover"}:
        raise ReleaseError("Unsupported gimbal control-runtime adapter operation.")
    deployer = component.get("deployer")
    engine = component.get("adapter_engine")
    for artifact, path, expected_mode, expected_hash, label in (
        (deployer, CONTROL_RUNTIME_DEPLOYER, "100755", APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256, "wrapper"),
        (engine, CONTROL_RUNTIME_ENGINE, "100644", APPROVED_CONTROL_RUNTIME_ENGINE_SHA256, "engine"),
    ):
        if (
            not isinstance(artifact, dict)
            or artifact.get("path") != path
            or artifact.get("mode") != expected_mode
            or (mode != "recover" and artifact.get("sha256") != expected_hash)
        ):
            raise ReleaseError(f"Manifest does not name the pinned control-runtime release {label}.")
    wrapper_path = root / CONTROL_RUNTIME_DEPLOYER
    engine_path = root / CONTROL_RUNTIME_ENGINE
    if (
        hashlib.sha256(wrapper_path.read_bytes()).hexdigest() != APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256
        or hashlib.sha256(engine_path.read_bytes()).hexdigest() != APPROVED_CONTROL_RUNTIME_ENGINE_SHA256
    ):
        raise ReleaseError("Local control-runtime adapter files differ from their reviewed hashes.")
    release_id = release_id_override or _release_id(component, commit)
    pairs = [f"{item['path']}={item['sha256']}" for item in component["transfer_artifacts"]]
    completed = subprocess.run(
        ["bash", str(wrapper_path), mode, release_id, commit, *pairs],
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        timeout=180 if mode in {"apply", "recover"} else 30,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    try:
        payload = json.loads(stdout)
    except json.JSONDecodeError as error:
        raise ReleaseError(
            f"Lyra control-runtime adapter returned malformed JSON: {stderr.strip() or stdout.strip()}"
        ) from error
    if not isinstance(payload, dict):
        raise ReleaseError("Lyra control-runtime adapter result must be a JSON object.")
    if completed.returncode not in {0, 1}:
        raise ReleaseError("Lyra control-runtime adapter failed: " + str(payload.get("error") or stderr.strip()))
    if mode == "recover" and ((completed.returncode == 0) != (payload.get("status") == "recovered")):
        raise ReleaseError("Control-runtime recovery adapter result and exit status disagree.")
    return payload


FAILED_APPLY_RECOVERY_SCHEMA = "pan-tilt-gimbal.failed-apply-recovery.v1"


def _failed_apply_release_identity(component: dict[str, Any], commit: str) -> str:
    artifacts = component.get("transfer_artifacts")
    expected_paths = tuple(
        path for path in CONTROL_RUNTIME_ARTIFACTS
        if path != FAILED_APPLY_OMITTED_CONTROL_ARTIFACT
    )
    if (
        not isinstance(artifacts, list)
        or tuple(item.get("path") for item in artifacts if isinstance(item, dict)) != expected_paths
        or len(artifacts) != len(expected_paths)
    ):
        raise ReleaseError("Recovery supports only the sealed failed apply that omitted the Phase 1 T_ref module.")
    digest = hashlib.sha256()
    digest.update(f"source_commit={commit}\n".encode())
    for item in artifacts:
        path, artifact_hash = item.get("path"), item.get("sha256")
        if not isinstance(artifact_hash, str) or not SHA256_RE.fullmatch(artifact_hash):
            raise ReleaseError("Failed-apply manifest contains an invalid runtime artifact hash.")
        digest.update(f"{path}={artifact_hash}\n".encode())
    return digest.hexdigest()


def recover_failed_control_runtime_apply(
    manifest_path: Path,
    *,
    root: Path | None = None,
    receipt_path: Path | None = None,
) -> dict[str, Any]:
    """Restore only the known failed control-runtime apply described by a pinned manifest."""
    repository_root = (root or Path(__file__).resolve().parents[2]).resolve()
    manifest = load_manifest(manifest_path)
    revalidate_manifest(repository_root, manifest, check_dirty=False, for_verify=True)
    if (
        manifest.get("manifest_sha256") != FAILED_APPLY_MANIFEST_SHA256
        or manifest.get("commit") != FAILED_APPLY_SOURCE_COMMIT
    ):
        raise ReleaseError("Recovery is restricted to the exact known failed apply manifest and source commit.")
    components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(components) != 1 or components[0].get("id") != "gimbal-control-runtime":
        raise ReleaseError("Failed-apply recovery accepts only one selected gimbal-control-runtime manifest.")
    component = components[0]
    release_id = _failed_apply_release_identity(component, manifest["commit"])
    evidence_path = receipt_path or manifest_path.with_name(
        f"{manifest_path.stem}.recovery-receipt.json"
    )
    if evidence_path.resolve() == manifest_path.resolve():
        raise ReleaseError("Recovery receipt must not overwrite its source manifest.")
    if (
        not evidence_path.parent.is_dir()
        or not os.access(evidence_path.parent, os.W_OK | os.X_OK)
        or evidence_path.exists()
        or evidence_path.is_symlink()
    ):
        raise ReleaseError("Recovery evidence path must be writable and unused before contacting the adapter.")
    try:
        payload = _run_control_runtime_adapter(
            repository_root,
            "recover",
            component,
            manifest["commit"],
            release_id_override=release_id,
        )
        adapter_error = None
    except (ReleaseError, OSError, subprocess.SubprocessError) as error:
        payload = None
        adapter_error = f"{type(error).__name__}: {error}"
    adapter_status = payload.get("status") if isinstance(payload, dict) else "unknown"
    if adapter_status not in {"recovered", "refused", "failed", "unknown"}:
        adapter_status = "unknown"
    if adapter_status == "recovered":
        checks = payload.get("checks")
        restored_checks = payload.get("restored_runtime_checks")
        evidence = payload.get("evidence")
        if (
            payload.get("schema") != "pan-tilt-gimbal.failed-apply-recovery-result.v1"
            or not isinstance(checks, dict) or not checks or not all(value is True for value in checks.values())
            or not isinstance(restored_checks, dict) or not restored_checks
            or not all(value is True for value in restored_checks.values())
            or payload.get("ingress_gate_left_in_place") is not False
            or not isinstance(evidence, dict)
            or evidence.get("ingress_gate_removed_after_verification") is not True
        ):
            adapter_status = "unknown"
    receipt: dict[str, Any] = {
        "schema": FAILED_APPLY_RECOVERY_SCHEMA,
        "status": adapter_status,
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "commit": manifest["commit"],
        "component_id": "gimbal-control-runtime",
        "failed_release_id": release_id,
        "evidence": payload if isinstance(payload, dict) else {"adapter_error": adapter_error},
        "receipt_sha256": "",
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(evidence_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode())
    return {"receipt": receipt, "receipt_path": str(evidence_path)}


def verify_release(root: Path, manifest: dict[str, Any], *, preflight: bool = False) -> dict[str, Any]:
    revalidate_manifest(root, manifest, check_dirty=preflight, for_verify=not preflight)
    runtime_components = _runtime_components_for_operation(manifest, require_selection=preflight)
    if not runtime_components:
        return {
            "schema": "pan-tilt-gimbal.release-verification.v1",
            "manifest_sha256": manifest["manifest_sha256"],
            "passed": True,
            "components": [],
            "note": "Manifest has no runtime services.",
        }

    if preflight:
        if len(runtime_components) != 1 or runtime_components[0]["id"] not in {
            "legacy-tft-migration",
            "gimbal-control-runtime",
            "fan-control",
            "tailnet-panel",
            "imu-observer",
            "tft-status-deployer",
            "camera-stream",
        }:
            raise ReleaseError("Preflight requires exactly one supported Lyra runtime component.")
        if GitRepository(root).head() != manifest["commit"]:
            raise ReleaseError("Preflight requires the candidate commit to remain checked-out HEAD.")
        component = (
            _migration_component(manifest)
            if runtime_components[0]["id"] == "legacy-tft-migration"
            else _control_runtime_component(manifest)
            if runtime_components[0]["id"] == "gimbal-control-runtime"
            else _fan_control_component(manifest)
            if runtime_components[0]["id"] == "fan-control"
            else _tailnet_panel_component(manifest)
            if runtime_components[0]["id"] == "tailnet-panel"
            else _camera_stream_component(manifest)
            if runtime_components[0]["id"] == "camera-stream"
            else _imu_observer_component(manifest)
            if runtime_components[0]["id"] == "imu-observer"
            else _tft_status_component(manifest)
        )
        if not component["apply_supported"]:
            raise ReleaseError(
                "Runtime component is not eligible for preflight: " + "; ".join(component["refusal_reasons"])
            )
        release_id = _release_id(component, manifest["commit"])
        if component["id"] == "legacy-tft-migration":
            remote = _run_remote(LYRA_TARGET, "preflight", release_id)
            result = _preflight_receipt(manifest, remote)
        elif component["id"] == "gimbal-control-runtime":
            remote = _run_control_runtime_adapter(root, "preflight", component, manifest["commit"])
            result = _control_runtime_preflight_receipt(manifest, remote)
        elif component["id"] == "fan-control":
            remote = _run_fan_control_adapter(root, "preflight", component, manifest["commit"])
            result = _fan_control_preflight_receipt(manifest, remote)
        elif component["id"] == "camera-stream":
            remote = _run_camera_stream_adapter(root, "preflight", component, manifest["commit"])
            result = _camera_stream_preflight_receipt(manifest, remote)
        else:
            if component["id"] == "tailnet-panel":
                remote = _run_tailnet_panel_adapter(root, "preflight", component, manifest["commit"])
                result = _tailnet_panel_preflight_receipt(manifest, remote)
            elif component["id"] == "imu-observer":
                remote = _run_imu_observer_adapter(root, "preflight", component, manifest["commit"])
                result = _imu_observer_preflight_receipt(manifest, remote)
            else:
                remote = _run_tft_status_adapter(root, "preflight", component, manifest["commit"])
                result = _tft_status_preflight_receipt(manifest, remote)
        result["passed"] = result["passed"] and component["apply_supported"]
        return result

    output_components: list[dict[str, Any]] = []
    all_passed = True
    for component in runtime_components:
        if component["id"] == "legacy-tft-migration":
            release_id = _release_id(component, manifest["commit"])
            remote = _run_remote(LYRA_TARGET, "verify", release_id)
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": release_id,
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "services": remote.get("services", {}),
                "running_release_identity": remote.get("running_release_identity", "unknown"),
                "running_release_identity_source": remote.get("running_release_identity_source"),
                "process_id": remote.get("process_id", "unknown"),
                "status_release_id_cross_check": remote.get("status_release_id_cross_check", "unknown"),
                "runtime_panel_compatible": remote.get("runtime_panel_compatible", "unknown"),
                "boot_persistence_verified": remote.get("boot_persistence_verified") is True,
                "backup_dir": remote.get("backup_dir"),
                "rollback_backup_checks": remote.get("rollback_backup_checks", {}),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        elif component["id"] == "gimbal-control-runtime":
            remote = _run_control_runtime_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "running_release_identity": remote.get("process", {}),
                "api_status": remote.get("api_status", {}),
                "services": remote.get("services", {}),
                "can_holder_roles": remote.get("can_holder_roles", {}),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        elif component["id"] == "fan-control":
            remote = _run_fan_control_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "running_release_identity": remote.get("evidence", {}).get("runtime_release", {}),
                "fan_status": {
                    "pi_board": remote.get("evidence", {}).get("board_fan", {}),
                    "nidec_pair": remote.get("evidence", {}).get("nidec_fan", {}),
                    "nidec_pwm": remote.get("evidence", {}).get("pwm", {}),
                    "configured_pins": remote.get("evidence", {}).get("configured_pins", {}),
                    "pending_reboot_reasons": remote.get("evidence", {}).get("pending_reboot_reasons", []),
                },
                "motor_api": remote.get("evidence", {}).get("motor_api", {}),
                "gpio17": remote.get("evidence", {}).get("gpio17", {}),
                "preserved_services": remote.get("evidence", {}).get("preserved_services", {}),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        elif component["id"] == "tailnet-panel":
            remote = _run_tailnet_panel_adapter(root, "verify", component, manifest["commit"])
            remote_rollback_supported = remote.get("rollback_supported")
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "running_release_identity": remote.get("process", {}),
                "tailnet_url": remote.get("tailnet_url"),
                "rollback_supported": remote_rollback_supported if type(remote_rollback_supported) is bool else None,
            }
        elif component["id"] == "imu-observer":
            remote = _run_imu_observer_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "running_release_identity": remote.get("evidence", {}).get("runtime_status", {}).get("runtime_release", {}),
                "sample_stream": remote.get("evidence", {}).get("sse_probe", {}),
                "preserved_services": remote.get("evidence", {}).get("preserved_services", {}),
            }
        elif component["id"] == "tft-status-deployer":
            remote = _run_tft_status_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "running_release_identity": remote.get("runtime_release", {}),
                "preserved_services": remote.get("preserved_services", {}),
                "gpio17_unchanged": remote.get("gpio17_unchanged"),
                "framebuffer_writer_pids": remote.get("framebuffer_writer_pids", []),
                "fbcon_parameter_effective": remote.get("fbcon_parameter_effective"),
                "reboot_required": remote.get("reboot_required"),
                "backup_directory": remote.get("backup_directory"),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        elif component["id"] == "camera-stream":
            remote = _run_camera_stream_adapter(root, "verify", component, manifest["commit"])
            report = {
                "id": component["id"],
                "host": component["host"],
                "expected_release_identity": _release_id(component, manifest["commit"]),
                "source_commit": manifest["commit"],
                "passed": remote.get("passed") is True,
                "checks": remote.get("checks", {}),
                "state": remote.get("state", {}),
                "backup_directory": remote.get("backup_directory"),
                "rollback_supported": remote.get("rollback_supported") is True,
            }
        else:
            services = component["services"]
            if any(service["host"] != LYRA_HOST for service in services):
                raise ReleaseError(f"No read-only verifier is registered for host {component['host']}.")
            units = sorted({service["unit"] for service in services})
            remote = _run_remote(LYRA_TARGET, "snapshot", "", units)
            states = remote.get("services", {})
            report = {
                "id": component["id"],
                "host": component["host"],
                "passed": False,
                "services": states,
                "running_release_identity": remote.get("running_release_identity", {}),
                "note": "Service state is reported read-only; no component health probe is registered.",
            }
        all_passed = all_passed and report["passed"]
        output_components.append(report)

    return {
        "schema": "pan-tilt-gimbal.release-verification.v1",
        "manifest_sha256": manifest["manifest_sha256"],
        "passed": all_passed,
        "components": output_components,
    }


def _atomic_write_new(path: Path, content: bytes, mode: int = 0o600) -> None:
    if not path.parent.is_dir():
        raise ReleaseError(f"Receipt parent directory does not exist: {path.parent}")
    descriptor = -1
    temporary_path: str | None = None
    try:
        descriptor, temporary_path = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
        os.fchmod(descriptor, mode)
        with os.fdopen(descriptor, "wb") as stream:
            descriptor = -1
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
        os.link(temporary_path, path)
    except OSError as error:
        raise ReleaseError(f"Refusing to overwrite or incompletely write receipt {path}: {error}") from error
    finally:
        if descriptor >= 0:
            os.close(descriptor)
        if temporary_path is not None:
            try:
                os.unlink(temporary_path)
            except FileNotFoundError:
                pass


def _apply_tailnet_panel_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _tailnet_panel_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Lyra panel apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "tailnet-panel":
        raise ReleaseError("Lyra panel apply requires exactly one runtime component and no mixed service release.")
    if not component["transfer_artifacts"]:
        raise ReleaseError("Manifest contains no allowlisted Lyra panel artifacts.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "tailnet-panel":
        raise ReleaseError("Preflight receipt is not for the Lyra tailnet panel.")
    if preflight.get("tailnet_url") != "https://lyra-monitor.tail8c391d.ts.net":
        raise ReleaseError("Preflight receipt does not identify the approved tailnet URL.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    deployer = component.get("deployer")
    if (
        not isinstance(deployer, dict)
        or deployer.get("path") != TAILNET_PANEL_DEPLOYER
        or deployer.get("sha256") != APPROVED_TAILNET_PANEL_DEPLOYER_SHA256
    ):
        raise ReleaseError("Lyra panel deployer is absent or does not match the reviewed hash.")
    payload = _run_tailnet_panel_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("tailnet_url") != "https://lyra-monitor.tail8c391d.ts.net"
        or not isinstance(checks, dict)
        or set(checks) != TAILNET_PANEL_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        raise ReleaseError(
            "Lyra panel deployer returned success without the exact verified runtime receipt; "
            "deployment state requires read-only verification."
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-panel/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}",
            backup_directory,
        )
        is None
    ):
        raise ReleaseError("Lyra panel deployer returned no valid rollback backup directory.")
    preserved_services = payload.get("preserved_services")
    if not isinstance(preserved_services, dict) or set(preserved_services) != TAILNET_PANEL_PRESERVED_SERVICES:
        raise ReleaseError("Lyra panel deployer returned an incomplete unaffected-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["tailnet-panel"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def _apply_fan_control_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _fan_control_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Shared fan-control apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "fan-control":
        raise ReleaseError("Fan-control apply requires exactly one runtime component and no mixed service release.")
    if [item.get("path") for item in component["transfer_artifacts"]] != list(FAN_CONTROL_ARTIFACTS):
        raise ReleaseError("Manifest does not contain the exact shared fan-control artifact closure.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "fan-control":
        raise ReleaseError("Preflight receipt is not for the shared fan-control component.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_fan_control_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("gpio17_or_can_commands_sent") is not False
        or payload.get("reboot_performed") is not False
        or payload.get("boot_persistence_verified") is not False
        or not isinstance(checks, dict)
        or set(checks) != FAN_CONTROL_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        failed_checks = sorted(key for key, value in checks.items() if value is not True) if isinstance(checks, dict) else None
        raise ReleaseError(
            "Lyra fan adapter returned success without the exact cooling, open-drain PWM, motor-state-preservation, "
            "and service-interference receipt. "
            + json.dumps({"failed_checks": failed_checks, "error": str(payload.get("error", ""))[:500]}, sort_keys=True)
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-fan-api/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}",
            backup_directory,
        ) is None
    ):
        raise ReleaseError("Lyra fan adapter returned no valid rollback backup directory.")
    preserved = payload.get("preserved_services")
    if not isinstance(preserved, dict) or set(preserved) != FAN_CONTROL_PRESERVED_SERVICES:
        raise ReleaseError("Lyra fan adapter returned an incomplete preserved-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["fan-control"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "can_or_motor_commands_sent": False,
            "cpu_fan_profile_preserved": True,
            "both_fan_groups_controlled_by_shared_service": True,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def _apply_control_runtime_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _control_runtime_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Gimbal control-runtime apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "gimbal-control-runtime":
        raise ReleaseError("Control-runtime apply requires exactly one runtime component and no mixed service release.")
    if [item.get("path") for item in component["transfer_artifacts"]] != list(CONTROL_RUNTIME_ARTIFACTS):
        raise ReleaseError("Manifest does not contain the exact monolithic control-runtime artifact set.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "gimbal-control-runtime":
        raise ReleaseError("Preflight receipt is not for the gimbal control-runtime component.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_control_runtime_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("gpio17_or_can_commands_sent") is not False
        or not isinstance(checks, dict)
        or set(checks) != CONTROL_RUNTIME_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        failed_checks = (
            sorted(key for key, value in checks.items() if value is not True)
            if isinstance(checks, dict)
            else None
        )
        adapter_diagnostic = {
            "status": payload.get("status"),
            "error": str(payload.get("error", ""))[:500],
            "failed_checks": failed_checks,
            "recovery": payload.get("recovery") if isinstance(payload.get("recovery"), dict) else None,
        }
        raise ReleaseError(
            "Lyra control-runtime adapter returned success without the exact process, GPIO17, CAN-owner, "
            "and service-preservation receipt; deployment state requires read-only verification. "
            + json.dumps(adapter_diagnostic, sort_keys=True)
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/home/chenliangyu/pan-tilt-gimbal/releases/control-runtime-backups/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}\.json",
            backup_directory,
        ) is None
    ):
        raise ReleaseError("Lyra control-runtime adapter returned no valid rollback backup path.")

    panel_effect = component["ancillary_service_effects"]
    services_before = payload.get("services_before")
    services_after = payload.get("services_after")
    if (
        panel_effect != COMPONENT_ANCILLARY_SERVICE_EFFECTS["gimbal-control-runtime"]
        or payload.get("panel_restored") is not True
        or not isinstance(services_before, dict)
        or not isinstance(services_after, dict)
    ):
        raise ReleaseError("Control-runtime adapter did not prove its declared ancillary panel lifecycle effect.")
    panel_unit = panel_effect[0]["unit"]
    panel_before = services_before.get(panel_unit)
    panel_after = services_after.get(panel_unit)
    active_before = panel_before.get("active") if isinstance(panel_before, dict) else None
    active_after = panel_after.get("active") if isinstance(panel_after, dict) else None
    if (
        active_before not in {"active", "inactive"}
        or active_after != active_before
        or not checks.get("panel_service_restored")
    ):
        raise ReleaseError("Control-runtime adapter could not verify the panel's pre-release state was restored.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["gimbal-control-runtime"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "ancillary_effect_receipts": [
            {
                **panel_effect[0],
                "verified": True,
                "active_before": active_before,
                "active_after": active_after,
            }
        ],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def _apply_imu_observer_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _imu_observer_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("IMU observer apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "imu-observer":
        raise ReleaseError("IMU observer apply requires exactly one runtime component and no mixed service release.")
    if len(component["transfer_artifacts"]) != len(IMU_OBSERVER_ARTIFACTS):
        raise ReleaseError("Manifest does not contain the complete IMU observer release artifact set.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "imu-observer":
        raise ReleaseError("Preflight receipt is not for the IMU observer.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_imu_observer_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or not isinstance(checks, dict)
        or set(checks) != IMU_OBSERVER_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
        or payload.get("gpio17_or_can_commands_sent") is not False
    ):
        raise ReleaseError(
            "Lyra observer adapter returned success without the exact 52 Hz stream and non-interference receipt; "
            "deployment state requires read-only verification."
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-imu-observer/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}",
            backup_directory,
        ) is None
    ):
        raise ReleaseError("Lyra IMU observer adapter returned no valid rollback backup directory.")
    preserved_services = payload.get("preserved_services")
    if not isinstance(preserved_services, dict) or set(preserved_services) != IMU_OBSERVER_PRESERVED_SERVICES:
        raise ReleaseError("Lyra IMU observer adapter returned an incomplete preserved-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["imu-observer"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def _apply_tft_status_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _tft_status_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("TFT status apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "tft-status-deployer":
        raise ReleaseError("TFT status apply requires exactly one runtime component and no mixed service release.")
    if len(component["transfer_artifacts"]) != len(TFT_STATUS_ARTIFACTS):
        raise ReleaseError("Manifest does not contain the complete TFT status release artifact set.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "tft-status-deployer":
        raise ReleaseError("Preflight receipt is not for the TFT status renderer.")

    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_tft_status_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("gpio17_unchanged") is not True
        or payload.get("can_or_motor_commands_sent") is not False
        or not isinstance(checks, dict)
        or set(checks) != TFT_STATUS_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        raise ReleaseError(
            "TFT status adapter returned success without the exact screen-frame and non-interference receipt; "
            "deployment state requires read-only verification."
        )
    boot_console_isolation = payload.get("boot_console_isolation")
    if not isinstance(boot_console_isolation, dict) or set(boot_console_isolation) != {
        "parameter",
        "persisted",
        "effective_this_boot",
        "reboot_required",
        "cmdline_before_sha256",
        "cmdline_after_sha256",
    }:
        raise ReleaseError("TFT status adapter returned no valid boot-console isolation receipt.")
    if (
        boot_console_isolation.get("parameter") != "fbcon=map:1"
        or boot_console_isolation.get("persisted") is not True
        or type(boot_console_isolation.get("effective_this_boot")) is not bool
        or type(boot_console_isolation.get("reboot_required")) is not bool
        or boot_console_isolation["reboot_required"] != (not boot_console_isolation["effective_this_boot"])
        or any(
            not isinstance(boot_console_isolation.get(key), str)
            or not SHA256_RE.fullmatch(boot_console_isolation[key])
            for key in ("cmdline_before_sha256", "cmdline_after_sha256")
        )
    ):
        raise ReleaseError("TFT status adapter returned an inconsistent boot-console isolation receipt.")
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-tft-status/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}",
            backup_directory,
        ) is None
    ):
        raise ReleaseError("TFT status adapter returned no valid rollback backup directory.")
    preserved_services = payload.get("preserved_services")
    if not isinstance(preserved_services, dict) or set(preserved_services) != TFT_STATUS_PRESERVED_SERVICES:
        raise ReleaseError("TFT status adapter returned an incomplete preserved-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["tft-status-deployer"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "boot_console_isolation": boot_console_isolation,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def _apply_camera_stream_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    component = _camera_stream_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Camera-stream apply is not supported: " + "; ".join(component["refusal_reasons"]))
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) != 1 or runtime_components[0]["id"] != "camera-stream":
        raise ReleaseError("Camera-stream apply requires exactly one runtime component and no mixed service release.")
    if [item.get("path") for item in component["transfer_artifacts"]] != list(CAMERA_STREAM_ARTIFACTS):
        raise ReleaseError("Manifest does not contain the exact camera unit and configuration artifact set.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "camera-stream":
        raise ReleaseError("Preflight receipt is not for the camera-stream component.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    payload = _run_camera_stream_adapter(root, "apply", component, manifest["commit"])
    checks = payload.get("checks")
    release_id = _release_id(component, manifest["commit"])
    if (
        payload.get("status") != "success"
        or payload.get("release_id") != release_id
        or payload.get("rollback_supported") is not True
        or payload.get("reboot_performed") is not False
        or payload.get("recording_enabled") is not False
        or payload.get("can_or_motor_commands_sent") is not False
        or not isinstance(checks, dict)
        or set(checks) != CAMERA_STREAM_RUNTIME_CHECKS
        or not all(value is True for value in checks.values())
    ):
        raise ReleaseError(
            "Camera-stream adapter returned success without the exact disabled-service, Tailnet-only, "
            "recording-off, and non-interference receipt; deployment state requires read-only verification."
        )
    backup_directory = payload.get("backup_directory")
    if (
        not isinstance(backup_directory, str)
        or re.fullmatch(
            rf"/var/backups/pan-tilt-gimbal-camera-stream/[0-9]{{8}}T[0-9]{{6}}Z-{release_id[:12]}",
            backup_directory,
        ) is None
    ):
        raise ReleaseError("Camera-stream adapter returned no valid rollback backup directory.")
    preserved = payload.get("preserved_services")
    if not isinstance(preserved, dict) or set(preserved) != CAMERA_STREAM_PRESERVED_SERVICES:
        raise ReleaseError("Camera-stream adapter returned an incomplete preserved-service snapshot.")

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["camera-stream"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup_directory},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "api_service_unchanged": True,
            "control_service_unchanged": True,
            "other_services_unchanged": True,
            "camera_service_left_disabled": True,
            "recording_enabled": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_result": payload}


def apply_release(
    root: Path,
    manifest: dict[str, Any],
    preflight_path: Path,
    receipt_path: Path,
) -> dict[str, Any]:
    revalidate_manifest(root, manifest, check_dirty=True)
    git = GitRepository(root)
    if git.head() != manifest["commit"]:
        raise ReleaseError("Apply requires the candidate commit to be the checked-out HEAD.")
    if manifest["non_head_override"]:
        raise ReleaseError("A non-HEAD plan is read-only and cannot be applied.")
    runtime_components = _runtime_components_for_operation(manifest, require_selection=True)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "gimbal-control-runtime":
        return _apply_control_runtime_release(root, manifest, preflight_path, receipt_path)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "fan-control":
        return _apply_fan_control_release(root, manifest, preflight_path, receipt_path)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "tailnet-panel":
        return _apply_tailnet_panel_release(root, manifest, preflight_path, receipt_path)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "imu-observer":
        return _apply_imu_observer_release(root, manifest, preflight_path, receipt_path)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "tft-status-deployer":
        return _apply_tft_status_release(root, manifest, preflight_path, receipt_path)
    if len(runtime_components) == 1 and runtime_components[0]["id"] == "camera-stream":
        return _apply_camera_stream_release(root, manifest, preflight_path, receipt_path)
    component = _migration_component(manifest)
    if not component["apply_supported"]:
        raise ReleaseError("Apply is not supported: " + "; ".join(component["refusal_reasons"]))
    selected_id = _validate_runtime_selection(manifest)
    if selected_id != "legacy-tft-migration":
        raise ReleaseError("Selected runtime component has no registered apply adapter: " + str(selected_id))
    if not component["transfer_artifacts"]:
        raise ReleaseError("Manifest contains no allowlisted transfer artifacts.")
    preflight = _load_preflight(preflight_path, manifest)
    if preflight.get("component_id") != "legacy-tft-migration":
        raise ReleaseError("Preflight receipt is not for the legacy TFT migration.")
    if preflight.get("checks", {}).get("migration_lock_clear") is not True:
        raise ReleaseError("A conflicting TFT migration lock was observed.")
    if not receipt_path.parent.is_dir() or not os.access(receipt_path.parent, os.W_OK | os.X_OK):
        raise ReleaseError(f"Receipt parent directory is not writable: {receipt_path.parent}")
    if receipt_path.exists() or receipt_path.is_symlink():
        raise ReleaseError(f"Receipt already exists; refusing to overwrite it: {receipt_path}")

    deployer = component.get("deployer")
    if not isinstance(deployer, dict) or deployer.get("path") != MIGRATION_DEPLOYER:
        raise ReleaseError("Manifest does not name the dedicated legacy TFT migration deployer.")
    if deployer.get("sha256") != APPROVED_MIGRATION_DEPLOYER_SHA256:
        raise ReleaseError("Dedicated migration deployer hash is not allowlisted.")

    release_id = _release_id(component, manifest["commit"])
    completed = subprocess.run(
        ["bash", str(root / MIGRATION_DEPLOYER), LYRA_TARGET],
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    stdout = _decode(completed.stdout)
    stderr = _decode(completed.stderr)
    if completed.returncode:
        raise ReleaseError(
            "Dedicated migration deployer refused or failed; no success receipt was written.\n"
            + (stderr.strip() or stdout.strip())
        )
    success = re.search(rf"^TFT_MIGRATION_RUNTIME_OK release_id={re.escape(release_id)}(?:\s|$)", stdout, re.MULTILINE)
    backup = re.search(
        r"^PERSISTENCE_PENDING reboot_required=yes reboot_performed=no backup=(/var/backups/pan-tilt-gimbal-tft-migrations/[0-9]{8}T[0-9]{6}Z-[0-9a-f]{12})$",
        stdout,
        re.MULTILINE,
    )
    untouched = re.search(r"^UNTOUCHED .* GPIO17=unchanged$", stdout, re.MULTILINE)
    if not success or not backup or not backup.group(1).endswith(f"-{release_id[:12]}") or not untouched:
        raise ReleaseError(
            "Migration returned success without the expected release, backup, and safety receipts; "
            "deployment state requires read-only verification.\n" + stdout.strip()
        )

    receipt = {
        "schema": RECEIPT_SCHEMA,
        "status": "success",
        "created_at_utc": _now_utc(),
        "manifest_sha256": manifest["manifest_sha256"],
        "selection_sha256": manifest["runtime_selection"]["selection_sha256"],
        "commit": manifest["commit"],
        "component_ids": ["legacy-tft-migration"],
        "release_id": release_id,
        "target": LYRA_TARGET,
        "service_actions": component["services"],
        "backup": {"known": True, "directory": backup.group(1)},
        "rollback_supported": True,
        "reboot_performed": False,
        "boot_persistence_verified": False,
        "safety_receipts": {
            "gpio17_unchanged": True,
            "temporary_experiments_stopped": False,
            "can_or_motor_commands_sent": False,
        },
    }
    receipt["receipt_sha256"] = _record_digest(receipt, "receipt_sha256")
    _atomic_write_new(receipt_path, (json.dumps(receipt, indent=2, sort_keys=True) + "\n").encode("utf-8"))
    return {"receipt": receipt, "deployer_stdout": stdout, "deployer_stderr": stderr}


def _read_rollback_snapshot(path: Path) -> tuple[int, os.stat_result, bytes]:
    flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0)
    try:
        descriptor = os.open(path, flags)
    except OSError as error:
        raise ReleaseError(f"Cannot safely open release receipt {path}: {error}") from error
    try:
        file_stat = os.fstat(descriptor)
        if not stat.S_ISREG(file_stat.st_mode) or file_stat.st_nlink != 1:
            raise ReleaseError("Release receipt must be a regular, single-link file.")
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as error:
            raise ReleaseError("Another operation currently holds the release receipt.") from error
        content = _read_descriptor(descriptor)
        _ensure_receipt_path_matches(path, file_stat)
        return descriptor, file_stat, content
    except BaseException:
        os.close(descriptor)
        raise


def _read_descriptor(descriptor: int) -> bytes:
    os.lseek(descriptor, 0, os.SEEK_SET)
    chunks: list[bytes] = []
    while chunk := os.read(descriptor, 65536):
        chunks.append(chunk)
    return b"".join(chunks)


def _ensure_receipt_path_matches(path: Path, expected_stat: os.stat_result) -> None:
    try:
        current = os.stat(path, follow_symlinks=False)
    except OSError as error:
        raise ReleaseError(f"Release receipt changed during rollback: {error}") from error
    if (
        not stat.S_ISREG(current.st_mode)
        or current.st_dev != expected_stat.st_dev
        or current.st_ino != expected_stat.st_ino
        or current.st_nlink != 1
    ):
        raise ReleaseError("Release receipt was replaced during rollback; refusing to overwrite it.")


def _validate_success_receipt(receipt: dict[str, Any]) -> None:
    expected_keys = {
        "schema",
        "status",
        "created_at_utc",
        "manifest_sha256",
        "commit",
        "component_ids",
        "release_id",
        "target",
        "service_actions",
        "backup",
        "rollback_supported",
        "reboot_performed",
        "safety_receipts",
        "receipt_sha256",
    }
    optional_keys = ("boot_persistence_verified", "selection_sha256", "ancillary_effect_receipts", "boot_console_isolation")
    allowed_key_sets = {
        frozenset(expected_keys | {key for key, include in zip(optional_keys, flags, strict=True) if include})
        for flags in itertools.product((False, True), repeat=len(optional_keys))
    }
    if receipt.get("schema") != RECEIPT_SCHEMA or frozenset(receipt) not in allowed_key_sets:
        raise ReleaseError("Release receipt does not match the supported receipt schema.")
    supplied = receipt.get("receipt_sha256")
    if not isinstance(supplied, str) or not SHA256_RE.fullmatch(supplied):
        raise ReleaseError("Release receipt integrity check failed.")
    if _record_digest(receipt, "receipt_sha256") != supplied:
        raise ReleaseError("Release receipt integrity check failed.")
    if "selection_sha256" in receipt and (
        not isinstance(receipt["selection_sha256"], str) or not SHA256_RE.fullmatch(receipt["selection_sha256"])
    ):
        raise ReleaseError("Release receipt has an invalid runtime selection digest.")
    if receipt.get("status") != "success":
        raise ReleaseError("Rollback requires a successful, verified release receipt.")
    component_ids = receipt.get("component_ids")
    if component_ids not in (["legacy-tft-migration"], ["gimbal-control-runtime"], ["tailnet-panel"], ["imu-observer"], ["camera-stream"], ["fan-control"], ["tft-status-deployer"]):
        raise ReleaseError("Rollback is supported only for component_ids naming one approved Lyra runtime component.")
    component_id = component_ids[0]
    if component_id == "gimbal-control-runtime" and "selection_sha256" in receipt:
        effects = receipt.get("ancillary_effect_receipts")
        expected_effect = COMPONENT_ANCILLARY_SERVICE_EFFECTS[component_id][0]
        if not isinstance(effects, list) or len(effects) != 1:
            raise ReleaseError("Control-runtime receipt omits proof of its ancillary panel lifecycle effect.")
        effect = effects[0]
        if (
            not isinstance(effect, dict)
            or set(effect) != {"host", "unit", "effect", "verified", "active_before", "active_after"}
            or any(effect.get(key) != value for key, value in expected_effect.items())
            or effect.get("verified") is not True
            or effect.get("active_before") not in {"active", "inactive"}
            or effect.get("active_after") != effect.get("active_before")
        ):
            raise ReleaseError("Control-runtime receipt has invalid ancillary panel restoration evidence.")
    elif "ancillary_effect_receipts" in receipt and receipt["ancillary_effect_receipts"] != []:
        raise ReleaseError("Release receipt claims an undeclared ancillary service effect.")
    if "boot_console_isolation" in receipt:
        isolation = receipt["boot_console_isolation"]
        if component_id != "tft-status-deployer" or not isinstance(isolation, dict) or set(isolation) != {
            "parameter",
            "persisted",
            "effective_this_boot",
            "reboot_required",
            "cmdline_before_sha256",
            "cmdline_after_sha256",
        }:
            raise ReleaseError("Release receipt has an invalid TFT boot-console isolation record.")
        if (
            isolation.get("parameter") != "fbcon=map:1"
            or isolation.get("persisted") is not True
            or type(isolation.get("effective_this_boot")) is not bool
            or isolation.get("reboot_required") is not (not isolation.get("effective_this_boot"))
            or not isinstance(isolation.get("cmdline_before_sha256"), str)
            or not SHA256_RE.fullmatch(isolation["cmdline_before_sha256"])
            or not isinstance(isolation.get("cmdline_after_sha256"), str)
            or not SHA256_RE.fullmatch(isolation["cmdline_after_sha256"])
        ):
            raise ReleaseError("Release receipt has an invalid TFT boot-console isolation record.")
    if receipt.get("rollback_supported") is not True:
        raise ReleaseError("Rollback is not supported by this release receipt.")
    if "boot_persistence_verified" in receipt and receipt["boot_persistence_verified"] is not False:
        raise ReleaseError("Rollback receipt cannot claim an unverified cold-boot state.")

    try:
        created = datetime.fromisoformat(str(receipt["created_at_utc"]).replace("Z", "+00:00"))
    except (TypeError, ValueError) as error:
        raise ReleaseError("Release receipt has an invalid creation timestamp.") from error
    if created.tzinfo is None:
        raise ReleaseError("Release receipt creation timestamp must include a timezone.")
    if (
        not isinstance(receipt.get("manifest_sha256"), str)
        or not SHA256_RE.fullmatch(receipt["manifest_sha256"])
        or not isinstance(receipt.get("commit"), str)
        or not COMMIT_RE.fullmatch(receipt["commit"])
        or not isinstance(receipt.get("release_id"), str)
        or not SHA256_RE.fullmatch(receipt["release_id"])
        or receipt.get("target") != LYRA_TARGET
        or receipt.get("reboot_performed") is not False
    ):
        raise ReleaseError("Release receipt contains invalid or unsupported runtime identity data.")

    expected_services = COMPONENTS[component_id]["services"]
    if receipt.get("service_actions") != expected_services:
        raise ReleaseError("Release receipt service actions do not match the approved runtime component.")
    backup = receipt.get("backup")
    backup_root = (
        "/var/backups/pan-tilt-gimbal-tft-migrations"
        if component_id == "legacy-tft-migration"
        else "/home/chenliangyu/pan-tilt-gimbal/releases/control-runtime-backups"
        if component_id == "gimbal-control-runtime"
        else "/var/backups/pan-tilt-gimbal-fan-api"
        if component_id == "fan-control"
        else "/var/backups/pan-tilt-gimbal-imu-observer"
        if component_id == "imu-observer"
        else "/var/backups/pan-tilt-gimbal-tft-status"
        if component_id == "tft-status-deployer"
        else "/var/backups/pan-tilt-gimbal-camera-stream"
        if component_id == "camera-stream"
        else "/var/backups/pan-tilt-gimbal-panel"
    )
    backup_suffix = r"\.json" if component_id == "gimbal-control-runtime" else ""
    if (
        not isinstance(backup, dict)
        or set(backup) != {"known", "directory"}
        or backup.get("known") is not True
        or not isinstance(backup.get("directory"), str)
        or re.fullmatch(
            rf"{re.escape(backup_root)}/[0-9]{{8}}T[0-9]{{6}}Z-{receipt['release_id'][:12]}{backup_suffix}",
            backup["directory"],
        )
        is None
    ):
        raise ReleaseError("Release receipt does not identify a valid known migration backup.")
    safety = receipt.get("safety_receipts")
    expected_safety = {
        "api_service_unchanged": True,
        "control_service_unchanged": True,
        "other_services_unchanged": True,
        "camera_service_left_disabled": True,
        "recording_enabled": False,
        "can_or_motor_commands_sent": False,
    } if component_id == "camera-stream" else {
        "gpio17_unchanged": True,
        "can_or_motor_commands_sent": False,
        "cpu_fan_profile_preserved": True,
        "both_fan_groups_controlled_by_shared_service": True,
    } if component_id == "fan-control" else {
        "gpio17_unchanged": True,
        "temporary_experiments_stopped": False,
        "can_or_motor_commands_sent": False,
    }
    if safety != expected_safety:
        raise ReleaseError("Release receipt safety evidence is invalid.")


def _atomic_replace_receipt(
    path: Path,
    descriptor: int,
    original_stat: os.stat_result,
    original_content: bytes,
    updated_content: bytes,
) -> None:
    temporary_path: str | None = None
    temporary_fd = -1
    try:
        temporary_fd, temporary_path = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
        os.fchmod(temporary_fd, stat.S_IMODE(original_stat.st_mode) & 0o777)
        with os.fdopen(temporary_fd, "wb") as stream:
            temporary_fd = -1
            stream.write(updated_content)
            stream.flush()
            os.fsync(stream.fileno())

        _ensure_receipt_path_matches(path, original_stat)
        current_stat = os.fstat(descriptor)
        if (
            current_stat.st_dev != original_stat.st_dev
            or current_stat.st_ino != original_stat.st_ino
            or current_stat.st_size != original_stat.st_size
            or current_stat.st_mtime_ns != original_stat.st_mtime_ns
            or current_stat.st_ctime_ns != original_stat.st_ctime_ns
            or _read_descriptor(descriptor) != original_content
        ):
            raise ReleaseError("Release receipt contents changed during rollback; refusing to overwrite them.")
        _ensure_receipt_path_matches(path, original_stat)
        os.replace(temporary_path, path)
        temporary_path = None
        directory_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0)
        directory_fd = os.open(path.parent, directory_flags)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    except ReleaseError:
        raise
    except OSError as error:
        raise ReleaseError(f"Could not atomically update release receipt {path}: {error}") from error
    finally:
        if temporary_fd >= 0:
            os.close(temporary_fd)
        if temporary_path is not None:
            try:
                os.unlink(temporary_path)
            except FileNotFoundError:
                pass


def rollback_release(receipt_path: Path, *, root: Path | None = None) -> dict[str, Any]:
    repository_root = (root or Path(__file__).resolve().parents[2]).resolve()
    descriptor, original_stat, original_content = _read_rollback_snapshot(receipt_path)
    try:
        try:
            receipt_value = json.loads(original_content.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            raise ReleaseError(f"Cannot read release receipt {receipt_path}: {error}") from error
        if not isinstance(receipt_value, dict):
            raise ReleaseError("Release receipt must contain a JSON object.")
        _validate_success_receipt(receipt_value)

        component_id = receipt_value["component_ids"][0]
        if component_id == "legacy-tft-migration":
            command = ["bash", str(repository_root / MIGRATION_DEPLOYER), "--rollback", receipt_value["release_id"]]
        elif component_id == "gimbal-control-runtime":
            wrapper_path = repository_root / CONTROL_RUNTIME_DEPLOYER
            engine_path = repository_root / CONTROL_RUNTIME_ENGINE
            if (
                not wrapper_path.is_file()
                or not os.access(wrapper_path, os.X_OK)
                or hashlib.sha256(wrapper_path.read_bytes()).hexdigest() != APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256
                or not engine_path.is_file()
                or hashlib.sha256(engine_path.read_bytes()).hexdigest() != APPROVED_CONTROL_RUNTIME_ENGINE_SHA256
            ):
                raise ReleaseError("Control-runtime rollback adapter files differ from their reviewed hashes.")
            command = [
                "bash",
                str(wrapper_path),
                "rollback",
                receipt_value["release_id"],
                receipt_value["commit"],
                "--backup",
                receipt_value["backup"]["directory"],
            ]
        elif component_id == "camera-stream":
            command = [
                "bash",
                str(repository_root / CAMERA_STREAM_DEPLOYER),
                "rollback",
                receipt_value["release_id"],
                "--backup",
                receipt_value["backup"]["directory"],
            ]
        elif component_id == "fan-control":
            wrapper_path = repository_root / FAN_CONTROL_DEPLOYER
            engine_path = repository_root / FAN_CONTROL_ENGINE
            if (
                not wrapper_path.is_file()
                or not os.access(wrapper_path, os.X_OK)
                or hashlib.sha256(wrapper_path.read_bytes()).hexdigest() != APPROVED_FAN_CONTROL_DEPLOYER_SHA256
                or not engine_path.is_file()
                or hashlib.sha256(engine_path.read_bytes()).hexdigest() != APPROVED_FAN_CONTROL_ENGINE_SHA256
            ):
                raise ReleaseError("Shared fan-control rollback adapter files differ from their reviewed hashes.")
            command = [
                "bash",
                str(wrapper_path),
                "rollback",
                receipt_value["release_id"],
                "-",
                "-",
                receipt_value["backup"]["directory"],
            ]
        elif component_id == "imu-observer":
            backup = receipt_value["backup"]["directory"]
            command = [
                "bash",
                str(repository_root / IMU_OBSERVER_DEPLOYER),
                "rollback",
                receipt_value["release_id"],
                "--backup",
                backup,
            ]
        elif component_id == "tft-status-deployer":
            remote_script = (
                "/opt/pan-tilt-gimbal-tft-display/releases/"
                f"{receipt_value['release_id']}/{TFT_STATUS_DEPLOYER}"
            )
            command = [
                "ssh",
                "-o",
                "BatchMode=yes",
                "-o",
                "ConnectTimeout=8",
                LYRA_TARGET,
                "sudo",
                "-n",
                "/usr/bin/python3",
                remote_script,
                "--remote",
                "rollback",
                receipt_value["release_id"],
            ]
        else:
            remote_script = (
                "/opt/pan-tilt-gimbal-panel/releases/"
                f"{receipt_value['release_id']}/tools/release/deploy_tailnet_panel.py"
            )
            command = [
                "ssh",
                "-o",
                "BatchMode=yes",
                "-o",
                "ConnectTimeout=8",
                LYRA_TARGET,
                "sudo",
                "-n",
                "/usr/bin/python3",
                remote_script,
                "--remote",
                "rollback",
                receipt_value["release_id"],
            ]
        try:
            completed = subprocess.run(
                command,
                cwd=repository_root,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
            )
        except OSError as error:
            label = ROLLBACK_COMPONENT_LABELS[component_id]
            raise ReleaseError(f"{label} rollback deployer could not be started: {error}") from error
        if completed.returncode != 0:
            stdout = _decode(completed.stdout) if isinstance(completed.stdout, bytes) else str(completed.stdout)
            stderr = _decode(completed.stderr) if isinstance(completed.stderr, bytes) else str(completed.stderr)
            label = ROLLBACK_COMPONENT_LABELS[component_id]
            raise ReleaseError(
                f"{label} rollback deployer failed; the local receipt was not changed.\n"
                + (stderr.strip() or stdout.strip())
            )

        if component_id == "legacy-tft-migration":
            expected_stdout = (
                "TFT_MIGRATION_ROLLED_BACK "
                f"release_id={receipt_value['release_id']} "
                "old_renderer=active runtime_panel=unchanged reboot_performed=no\n"
            ).encode("ascii")
            if not isinstance(completed.stdout, bytes) or completed.stdout != expected_stdout:
                actual_stdout = _decode(completed.stdout) if isinstance(completed.stdout, bytes) else repr(completed.stdout)
                raise ReleaseError(
                    "Legacy TFT rollback output was ambiguous; the local receipt was not changed.\n" + actual_stdout
                )
        elif component_id == "tailnet-panel":
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("Lyra panel rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("serve_restored") is not True
            ):
                raise ReleaseError("Lyra panel rollback output was ambiguous; receipt was not changed.")
        elif component_id == "tft-status-deployer":
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("TFT status rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("renderer_restored") is not True
                or rollback_result.get("gpio17_or_can_commands_sent") is not False
                or rollback_result.get("preserved_services_unchanged") is not True
            ):
                raise ReleaseError("TFT status rollback output was ambiguous; receipt was not changed.")
        elif component_id == "camera-stream":
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("Camera-stream rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("camera_files_restored") is not True
                or rollback_result.get("camera_service_state_restored") is not True
                or rollback_result.get("can_or_motor_commands_sent") is not False
            ):
                raise ReleaseError("Camera-stream rollback output was ambiguous; receipt was not changed.")
        elif component_id == "fan-control":
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("Shared fan-control rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("passed") is not True
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("gpio17_unchanged") is not True
                or rollback_result.get("can_or_motor_commands_sent") is not False
                or rollback_result.get("prior_fan_service_restored") is not True
                or rollback_result.get("cpu_settings_restored") is not True
                or rollback_result.get("preserved_services_restored") is not True
            ):
                raise ReleaseError("Shared fan-control rollback output was ambiguous; receipt was not changed.")
        elif component_id == "gimbal-control-runtime":
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("Control-runtime rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("gpio17_unchanged") is not True
                or rollback_result.get("imu_observer_restored") is not True
                or rollback_result.get("gpio17_or_can_commands_sent") is not False
            ):
                raise ReleaseError("Control-runtime rollback output was ambiguous; receipt was not changed.")
        else:
            try:
                rollback_result = json.loads(_decode(completed.stdout))
            except json.JSONDecodeError as error:
                raise ReleaseError("Lyra IMU observer rollback output was malformed; receipt was not changed.") from error
            if (
                not isinstance(rollback_result, dict)
                or rollback_result.get("status") != "rolled_back"
                or rollback_result.get("release_id") != receipt_value["release_id"]
                or rollback_result.get("observer_restored") is not True
                or rollback_result.get("gpio17_or_can_commands_sent") is not False
            ):
                raise ReleaseError("Lyra IMU observer rollback output was ambiguous; receipt was not changed.")

        updated = dict(receipt_value)
        updated["status"] = "rolled_back"
        updated["rollback"] = {
            "rolled_back_at_utc": _now_utc(),
            "output_sha256": hashlib.sha256(completed.stdout).hexdigest(),
        }
        updated["receipt_sha256"] = _record_digest(updated, "receipt_sha256")
        updated_content = (json.dumps(updated, indent=2, sort_keys=True) + "\n").encode("utf-8")
        _atomic_replace_receipt(receipt_path, descriptor, original_stat, original_content, updated_content)
        stderr = _decode(completed.stderr) if isinstance(completed.stderr, bytes) else str(completed.stderr)
        return {"receipt": updated, "deployer_stdout": _decode(completed.stdout), "deployer_stderr": stderr}
    finally:
        os.close(descriptor)


def _print_json(value: Any) -> None:
    print(json.dumps(value, indent=2, sort_keys=True, ensure_ascii=False))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)

    plan = commands.add_parser("plan", help="create a read-only, commit-pinned release manifest on stdout")
    plan.add_argument("--base", required=True, help="base commit for the candidate file diff")
    plan.add_argument("--commit", default="HEAD", help="candidate commit; defaults to HEAD")
    plan.add_argument(
        "--allow-non-head",
        action="store_true",
        help="allow a non-HEAD candidate for read-only review; apply will still refuse it",
    )
    plan.add_argument(
        "--component",
        action="append",
        dest="components",
        help="select the single changed, supported runtime component to preflight/apply (repeat is refused)",
    )

    status = commands.add_parser("status", help="read-only Lyra runtime inventory compared with a Git commit")
    status.add_argument("--compare", required=True, help="commit to compare with each component's running release")
    status.add_argument("--json", action="store_true", help="emit machine-readable JSON")
    status.add_argument("--verbose", action="store_true", help="show release ids, process times, services and file hashes")

    apply = commands.add_parser("apply", help="apply a saved, preflighted manifest through its allowlisted deployer")
    apply.add_argument("--manifest", type=Path, required=True)
    apply.add_argument("--preflight", type=Path, required=True)
    apply.add_argument("--receipt", type=Path, required=True)

    verify = commands.add_parser("verify", help="read-only service and running-process verification")
    verify.add_argument("--manifest", type=Path, required=True)
    verify.add_argument(
        "--preflight",
        action="store_true",
        help="emit a fresh, read-only preflight receipt for a later apply",
    )

    rollback = commands.add_parser("rollback", help="request rollback using an explicit recorded release receipt")
    rollback.add_argument("--receipt", type=Path, required=True)

    recover = commands.add_parser(
        "recover", help="restore the exact previous control-runtime release after the known failed apply"
    )
    recover.add_argument("--manifest", type=Path, required=True)
    recover.add_argument("--receipt", type=Path, help="local recovery evidence path; defaults beside the manifest")
    return parser


def main(argv: list[str] | None = None, *, root: Path | None = None) -> int:
    if sys.version_info[:2] != (3, 13):
        print("gimbal release CLI requires Python 3.13.", file=sys.stderr)
        return 2
    root = (root or Path(__file__).resolve().parents[2]).resolve()
    args = build_parser().parse_args(argv)
    try:
        if args.command == "plan":
            if args.components and len(args.components) != 1:
                raise ReleaseError("Exactly one --component may be selected; multi-component apply is unsupported.")
            manifest = build_manifest(
                root,
                args.base,
                args.commit,
                allow_non_head=args.allow_non_head,
                selected_component=args.components[0] if args.components else None,
            )
            _print_json(manifest)
            return 0
        if args.command == "status":
            result = gimbal_release_status.collect_runtime_status(
                root,
                args.compare,
                current_artifacts={
                    "tailnet-panel": TAILNET_PANEL_ARTIFACTS,
                    "gimbal-control-runtime": CONTROL_RUNTIME_ARTIFACTS,
                    "imu-observer": IMU_OBSERVER_ARTIFACTS,
                    "fan-control": FAN_CONTROL_ARTIFACTS,
                    "camera-stream": CAMERA_STREAM_ARTIFACTS,
                },
            )
            if args.json:
                _print_json(result)
            else:
                gimbal_release_status.print_status_table(result, verbose=args.verbose)
            return 0
        if args.command == "apply":
            manifest = load_manifest(args.manifest)
            result = apply_release(root, manifest, args.preflight, args.receipt)
            _print_json(result["receipt"])
            deployer_stdout = result.get("deployer_stdout", "")
            if deployer_stdout:
                print(deployer_stdout, end="")
            return 0
        if args.command == "verify":
            manifest = load_manifest(args.manifest)
            result = verify_release(root, manifest, preflight=args.preflight)
            _print_json(result)
            return 0 if result.get("passed") is True else 1
        if args.command == "rollback":
            result = rollback_release(args.receipt, root=root)
            _print_json(result["receipt"])
            deployer_stdout = result.get("deployer_stdout", "")
            if deployer_stdout:
                print(deployer_stdout, end="")
            return 0
        if args.command == "recover":
            result = recover_failed_control_runtime_apply(
                args.manifest, root=root, receipt_path=args.receipt
            )
            _print_json(result["receipt"])
            return 0 if result["receipt"]["status"] == "recovered" else 1
    except (ReleaseError, gimbal_release_status.RuntimeStatusError) as error:
        print(f"Refusing release operation: {error}", file=sys.stderr)
        return 2
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
