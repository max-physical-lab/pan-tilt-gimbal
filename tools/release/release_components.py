"""Manifest/receipt schemas and the reviewed per-component definitions, checks and allowlists."""

from __future__ import annotations

import re
from typing import Any
if __package__:
    from .release_helpers import ReleaseError, _service
    from .release_host_journal import HOST_JOURNAL_COMPONENT
    from .release_paths import (
        CAMERA_STREAM_ARTIFACTS,
        CONTROL_RUNTIME_ARTIFACTS,
        FAN_CONTROL_ARTIFACTS,
        IMU_OBSERVER_ARTIFACTS,
        MIGRATION_ARTIFACTS,
        TAILNET_PANEL_ARTIFACTS,
        TFT_STATUS_ARTIFACTS,
    )
    from .release_pins import (
        APPROVED_CAMERA_STREAM_DEPLOYER_SHA256,
        APPROVED_CAMERA_STREAM_ENGINE_SHA256,
        APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256,
        APPROVED_CONTROL_RUNTIME_ENGINE_SHA256,
        APPROVED_FAN_CONTROL_DEPLOYER_SHA256,
        APPROVED_FAN_CONTROL_ENGINE_SHA256,
        APPROVED_IMU_OBSERVER_DEPLOYER_SHA256,
        APPROVED_MIGRATION_COMMIT,
        APPROVED_MIGRATION_DEPLOYER_SHA256,
        APPROVED_TAILNET_PANEL_DEPLOYER_SHA256,
        APPROVED_TFT_STATUS_DEPLOYER_SHA256,
        CAMERA_STREAM_DEPLOYER,
        CAMERA_STREAM_ENGINE,
        CONTROL_RUNTIME_DEPLOYER,
        CONTROL_RUNTIME_ENGINE,
        FAN_CONTROL_DEPLOYER,
        FAN_CONTROL_ENGINE,
        GENERATED_FIRMWARE_PATH,
        IMU_OBSERVER_DEPLOYER,
        LYRA_HOST,
        LYRA_TARGET,
        MIGRATION_DEPLOYER,
        TAILNET_PANEL_DEPLOYER,
        TFT_STATUS_DEPLOYER,
    )
else:
    from release_helpers import ReleaseError, _service
    from release_host_journal import HOST_JOURNAL_COMPONENT
    from release_paths import (
        CAMERA_STREAM_ARTIFACTS,
        CONTROL_RUNTIME_ARTIFACTS,
        FAN_CONTROL_ARTIFACTS,
        IMU_OBSERVER_ARTIFACTS,
        MIGRATION_ARTIFACTS,
        TAILNET_PANEL_ARTIFACTS,
        TFT_STATUS_ARTIFACTS,
    )
    from release_pins import (
        APPROVED_CAMERA_STREAM_DEPLOYER_SHA256,
        APPROVED_CAMERA_STREAM_ENGINE_SHA256,
        APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256,
        APPROVED_CONTROL_RUNTIME_ENGINE_SHA256,
        APPROVED_FAN_CONTROL_DEPLOYER_SHA256,
        APPROVED_FAN_CONTROL_ENGINE_SHA256,
        APPROVED_IMU_OBSERVER_DEPLOYER_SHA256,
        APPROVED_MIGRATION_COMMIT,
        APPROVED_MIGRATION_DEPLOYER_SHA256,
        APPROVED_TAILNET_PANEL_DEPLOYER_SHA256,
        APPROVED_TFT_STATUS_DEPLOYER_SHA256,
        CAMERA_STREAM_DEPLOYER,
        CAMERA_STREAM_ENGINE,
        CONTROL_RUNTIME_DEPLOYER,
        CONTROL_RUNTIME_ENGINE,
        FAN_CONTROL_DEPLOYER,
        FAN_CONTROL_ENGINE,
        GENERATED_FIRMWARE_PATH,
        IMU_OBSERVER_DEPLOYER,
        LYRA_HOST,
        LYRA_TARGET,
        MIGRATION_DEPLOYER,
        TAILNET_PANEL_DEPLOYER,
        TFT_STATUS_DEPLOYER,
    )


REPOSITORY_NAME = "pan-tilt-gimbal"
MANIFEST_SCHEMA = "pan-tilt-gimbal.release-manifest.v1"
PREFLIGHT_SCHEMA = "pan-tilt-gimbal.release-preflight.v1"
RECEIPT_SCHEMA = "pan-tilt-gimbal.release-receipt.v1"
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
IMU_OBSERVER_PREFLIGHT_CHECKS = frozenset(
    {
        "host_is_lyra",
        "target_is_pi4",
        "tailscale_running",
        "observer_active_and_enabled",
        "sensor_is_fresh_at_52hz",
        "i2c_device_owned_only_by_known_sensor_services",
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
        "i2c_device_owned_only_by_known_sensor_services",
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
        "description": "Shared Pi and Nidec fan API, PWM, power gate, CPU temperature and motor power inputs",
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
    "host-journal": HOST_JOURNAL_COMPONENT,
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
    "host-journal": LYRA_HOST,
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
    "host-journal": frozenset({("systemd-journald.service", "restart")}),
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
    "host-journal": "Host journal",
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
