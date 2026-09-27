# Repository extraction and deployment boundary

On 2026-09-27, the Pan/Tilt gimbal, SERVO42D, IMU, control-panel, Pi Camera Module live-view, and CAD scope was separated from `p900-re` into this independent repository. The snapshot reflects the source tree through `93f8590`; the Nikon P900 research project keeps its complete Git history, including the four fan-settings UX commits. No history was rewritten and no commits were cherry-picked.

The old `docs/lr7843-wiring.svg` was deliberately not carried forward: it shows the superseded GPIO27-motor / GPIO17-fan mapping, which conflicts with the current project wiring (GPIO17 motor-power gate; fan permanently connected). Do not use that historical diagram to wire hardware.

The extraction changes names and local paths for the gimbal stack. It does not deploy, restart, reconfigure, or inspect Pi services. Therefore this repository must not be described as the currently running Lyra release. Before a future deployment, reconcile the new unit names, service paths, camera stream configuration, and existing Pi state, then perform a separately authorized atomic rollout with readback and rollback evidence.

This extraction includes Pi Camera Module live-view support only. It does not include Nikon P900 USB/PTP control, video recording, or recording-file management.
