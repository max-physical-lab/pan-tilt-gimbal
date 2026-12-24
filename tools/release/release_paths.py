"""Artifact inventories, component path sets and the path-to-component classifier."""

from __future__ import annotations

from pathlib import PurePosixPath
if __package__:
    from .release_helpers import ReleaseError
    from .release_host_journal import HOST_JOURNAL_PATHS
    from .release_pins import (
        CAMERA_STREAM_DEPLOYER,
        CAMERA_STREAM_ENGINE,
        CONTROL_RUNTIME_DEPLOYER,
        CONTROL_RUNTIME_ENGINE,
        FAN_CONTROL_DEPLOYER,
        FAN_CONTROL_ENGINE,
        IMU_OBSERVER_DEPLOYER,
        MIGRATION_DEPLOYER,
        TAILNET_PANEL_DEPLOYER,
        TFT_STATUS_DEPLOYER,
    )
    from .retired_paths import RETIRED_PATH_COMPONENTS
else:
    from release_helpers import ReleaseError
    from release_host_journal import HOST_JOURNAL_PATHS
    from release_pins import (
        CAMERA_STREAM_DEPLOYER,
        CAMERA_STREAM_ENGINE,
        CONTROL_RUNTIME_DEPLOYER,
        CONTROL_RUNTIME_ENGINE,
        FAN_CONTROL_DEPLOYER,
        FAN_CONTROL_ENGINE,
        IMU_OBSERVER_DEPLOYER,
        MIGRATION_DEPLOYER,
        TAILNET_PANEL_DEPLOYER,
        TFT_STATUS_DEPLOYER,
    )
    from retired_paths import RETIRED_PATH_COMPONENTS


FAN_CONTROL_ARTIFACTS = (
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/hardware/__init__.py",
    "src/gimbalctl/service/__init__.py",
    "src/gimbalctl/hardware/cooling_api.py",
    "src/gimbalctl/hardware/fan.py",
    "src/gimbalctl/hardware/fan_constants.py",
    "src/gimbalctl/hardware/fan_outputs.py",
    "src/gimbalctl/hardware/fan_loop.py",
    "src/gimbalctl/hardware/fan_power.py",
    "src/gimbalctl/hardware/fan_sensors.py",
    "src/gimbalctl/hardware/fan_pins.py",
    "src/gimbalctl/hardware/i2c_budget.py",
    "src/gimbalctl/hardware/power_monitor.py",
    "src/gimbalctl/hardware/sensor_history.py",
    "src/gimbalctl/hardware/gpio.py",
    "src/gimbalctl/service/release_identity.py",
    "tools/gimbal_fan_api.py",
    "tools/gimbal_fan_failsafe.py",
    FAN_CONTROL_ENGINE,
    "deploy/units/pan-tilt-gimbal-fan-api.service",
    "deploy/config/gimbal-nidec-pwm-overlay.dts",
    "deploy/config/fan-pins.json",
    "deploy/config/power-monitor.json",
)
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
    "tools/control_runtime/encoder_poll_grid.py",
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
CAMERA_STREAM_ARTIFACTS = (
    "deploy/units/pan-tilt-gimbal-camera.service",
    "deploy/config/pan-tilt-gimbal-camera-mediamtx.yml",
    "tools/gimbal_camera_stream_supervisor.py",
)
IMU_OBSERVER_ARTIFACTS = (
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/hardware/__init__.py",
    "src/gimbalctl/service/__init__.py",
    "src/gimbalctl/hardware/i2c_budget.py",
    "src/gimbalctl/hardware/imu.py",
    "src/gimbalctl/hardware/imu_fifo.py",
    "src/gimbalctl/hardware/imu_stream.py",
    "src/gimbalctl/hardware/imu_timing.py",
    "src/gimbalctl/hardware/sensor_history.py",
    "src/gimbalctl/service/release_identity.py",
    "tools/gimbal_imu_observer.py",
    "tools/imu_observer/__init__.py",
    "tools/imu_observer/config.py",
    "tools/imu_observer/i2c_driver.py",
    "tools/imu_observer/observation_support.py",
    "tools/imu_observer/capture.py",
    "tools/imu_observer/sampling.py",
    "tools/release/deploy_imu_observer.py",
    "deploy/units/pan-tilt-gimbal-imu-observer-release.conf",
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
    "web/sensors.html",
    "web/sensors/clock.mjs",
    "web/sensors/imu-panel.mjs",
    "web/sensors/page.mjs",
    "web/sensors/power-panel.mjs",
    "web/sensors/rate-controls.mjs",
    "web/sensors/sensors.css",
    "web/sensors/source.mjs",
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
    "web/system/power-card.mjs",
    "web/system/page.mjs",
    "web/system/releases-card.mjs",
    "web/system/system.css",
    "web/system/verdict.mjs",
    "web/ui/chart.mjs",
    "web/ui/controls.mjs",
    "web/ui/decimate.mjs",
    "web/ui/dom.mjs",
    "web/ui/format.mjs",
    "web/ui/legend.mjs",
    "web/ui/live-chart.mjs",
    "web/ui/ring.mjs",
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
MIGRATION_ARTIFACTS = (
    "tools/gimbal_tft_display.py",
    "deploy/units/pan-tilt-gimbal-tft-display.service",
    "deploy/host-scripts/pan-tilt-gimbal-tft-backlight-on.sh",
    "deploy/units/pan-tilt-gimbal-tft-backlight.service",
    "deploy/config/pan-tilt-gimbal-st7789-config.txt",
)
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
# The shared package markers, gpio.py and release_identity.py belong to other components.
_FAN_SHARED_ARTIFACTS = {
    "src/gimbalctl/__init__.py",
    "src/gimbalctl/hardware/__init__.py",
    "src/gimbalctl/service/__init__.py",
    "src/gimbalctl/hardware/gpio.py",
    "src/gimbalctl/service/release_identity.py",
}
FAN_PATHS = (set(FAN_CONTROL_ARTIFACTS) - _FAN_SHARED_ARTIFACTS) | {FAN_CONTROL_DEPLOYER}
OBSERVER_PATHS = {
    "src/gimbalctl/hardware/imu.py",
    "src/gimbalctl/hardware/imu_fifo.py",
    "src/gimbalctl/hardware/imu_stream.py",
    "src/gimbalctl/hardware/imu_timing.py",
    "tools/gimbal_imu_observer.py",
    "tools/imu_observer/__init__.py",
    "tools/imu_observer/config.py",
    "tools/imu_observer/i2c_driver.py",
    "tools/imu_observer/observation_support.py",
    "tools/imu_observer/capture.py",
    "tools/imu_observer/sampling.py",
    "tools/release/deploy_imu_observer.py",
    "deploy/units/pan-tilt-gimbal-imu-observer.service",
    "deploy/units/pan-tilt-gimbal-imu-observer-release.conf",
    IMU_OBSERVER_DEPLOYER,
    "deploy/installers/deploy-gimbal-imu-observer.sh",
}
LOCAL_PANEL_PATHS = {"deploy/config/com.chenliangyu.pan-tilt-gimbal-panel.plist"}
TAILNET_PANEL_PATHS = set(TAILNET_PANEL_ARTIFACTS) | {TAILNET_PANEL_DEPLOYER}
OPERATOR_TOOL_PATHS = {
    "tools/phased_array_sim.html",
    "tools/diagnostics/__init__.py",
    "tools/reports/__init__.py",
    "tools/diagnostics/can_probe.py",
    "tools/diagnostics/sensor_rate.py",
    "tools/diagnostics/tft_bus_probe.py",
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
    "tools/gimbal_benchmark.py",
    *(f"tools/benchmark/{n}.py" for n in "__init__ port identity api imu points plan capture safety runner sphere sim analysis plots canload health soak curves".split()),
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
    "tools/release/release_adapters.py",
    "tools/release/release_apply.py",
    "tools/release/release_components.py",
    "tools/release/release_firmware.py",
    "tools/release/release_git.py",
    "tools/release/release_helpers.py",
    "tools/release/release_host_journal.py",
    "tools/release/release_host_journal_ops.py",
    "tools/release/release_manifest.py",
    "tools/release/release_paths.py",
    "tools/release/release_pins.py",
    "tools/release/release_preflight.py",
    "tools/release/release_recovery.py",
    "tools/release/release_remote.py",
    "tools/release/release_rollback.py",
    "tools/release/release_verify.py",
    "tools/release/status.py",
    "tools/release/status_identity.py",
    "tools/release/retired_paths.py",
    "tools/release/runtime_status.py",
    "tests/release/conftest.py",
    "tests/release/gimbal_release_support.py",
    "tests/release/release_namespace.py",
    "tests/release/test_release_component_apply.py",
    "tests/release/test_release_control_runtime_adapter.py",
    "tests/release/test_release_control_runtime_apply.py",
    "tests/release/test_release_failed_apply_recovery.py",
    "tests/release/test_release_inventory.py",
    "tests/release/test_release_manifest_gates.py",
    "tests/release/test_release_plan_components.py",
    "tests/release/test_release_remote_queries.py",
    "tests/release/test_release_rollback.py",
    "docs/gimbal-release.md",
}
TFT_DISPLAY_DEPLOYER_PATHS = {"deploy/installers/deploy-gimbal-tft-display.sh"}
# The legacy shell helper is refused by `apply` and never reaches Lyra; the pinned Python adapter
# (TFT_STATUS_DEPLOYER) ships the renderer. Editing the helper cannot change deployed bytes.
LEGACY_TFT_STATUS_HELPER_PATHS = {"deploy/installers/deploy-gimbal-tft-status.sh"}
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
    if path in LEGACY_TFT_STATUS_HELPER_PATHS:
        return "release-tooling"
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
    if path in HOST_JOURNAL_PATHS:
        return "host-journal"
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
    if path.startswith(("experiments/", "research_notes/")):
        return "experiment-evidence"
    if path in RETIRED_PATH_COMPONENTS:
        return RETIRED_PATH_COMPONENTS[path]
    raise ReleaseError(f"Unmapped changed path: {path}")
