# Historical record: repository extraction (2026-09-27)

On 2026-09-27, the Pan/Tilt gimbal, SERVO42D, IMU, control-panel, Pi Camera Module live-view, and CAD scope was separated from `p900-re` into this independent repository. The snapshot reflects the source tree through `93f8590`; the Nikon P900 research project keeps its complete Git history, including the four fan-settings UX commits. No history was rewritten and no commits were cherry-picked.

The old `docs/lr7843-wiring.svg` was deliberately not carried forward because it showed a superseded GPIO mapping. This records why the artifact was omitted at extraction; it is not a complete or current wiring diagram. Use the maintained hardware notes and verify physical wiring before hardware work.

At the time of extraction, the source-tree rename did not deploy, restart, reconfigure, or inspect Pi services. That dated fact does not establish today's Lyra or Oscar runtime. For current state, use a fresh read-only runtime check and the release receipts described in [`gimbal-release.md`](../gimbal-release.md); never infer deployment from this historical note.

This extraction includes Pi Camera Module live-view support only. It does not include Nikon P900 USB/PTP control, video recording, or recording-file management. Current scope and ownership are indexed in the [repo README](../../README.md) and [documentation index](../README.md).
