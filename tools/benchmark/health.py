"""Is the run's data still alive? Judged while the path runs, and again afterwards from the record alone.

A dead CAN bus does not stop the host: the F5 writes only reach the USB serial buffer and keep reporting success, and the
runtime says nothing until the path is over. The one signal that the recording has stopped being valid is the encoder
stream going silent while the path still runs. The longest gap of a healthy run is about 30 ms, so a quarter of a second
of silence is a dead bus, not jitter.

``assess`` repeats the judgement on any record, including ones written before the live check existed, so a run that
"completed" with a stream that ended early is still flagged when it is analysed.
"""

from __future__ import annotations

from typing import Any

import numpy as np

SILENCE_SECONDS = 0.25
RX_SILENCE_SECONDS = 3.0  # with auto-return off there are no rows to watch: the runtime's received-frame counter (read about once a second, from a cache that lags up to a second) must keep moving


def describe(silent: list[dict[str, Any]]) -> str:
    if any(x.get("stream") == "rx_frames" for x in silent):
        return f"the runtime received no CAN frame for {max(x['silent_s'] for x in silent):.1f} s while the path was running: the CAN bus is probably dead"
    axes = ", ".join(f"axis {x['node']} for {x['silent_s']:.2f} s" for x in silent)
    return f"encoder stream silent while the path was running ({axes}): the CAN bus is probably dead"


def assess(record: dict[str, Any], duration_s: float, enc_t: dict[str, np.ndarray]) -> dict[str, Any]:
    """Whether the record can be trusted: ``valid``, the reasons it cannot (``problems``) and where each encoder stream ended.

    ``enc_t`` holds the encoder row times of each axis in seconds since the path start; the stream must run to the planned
    path end, and the run must have completed.
    """
    problems: list[str] = []
    if record.get("outcome") != "completed":
        problems.append(f"run {record.get('outcome')}: {record.get('reason')}")
    live = (record.get("health") or {}).get("stream_silent") or []
    if live:
        problems.append(describe(live))
    last: dict[str, float | None] = {}
    settings = record.get("settings") or {}
    if settings.get("encoder_period_ms") == 0 and not settings.get("encoder_poll_hz"):
        return {"valid": not problems, "problems": problems, "encoder_last_row_s": last}  # auto-return off and nothing polling: the runtime keeps no encoder rows to judge
    for node, t in enc_t.items():
        last[node] = float(t[-1]) if len(t) else None
        if last[node] is None:
            problems.append(f"axis {node} recorded no encoder rows")
        elif last[node] < duration_s - SILENCE_SECONDS and not live:
            problems.append(f"axis {node} encoder stream ended at {last[node]:.2f} s, {duration_s - last[node]:.2f} s before the planned path end ({duration_s:.2f} s)")
    return {"valid": not problems, "problems": problems, "encoder_last_row_s": {n: None if v is None else round(v, 3) for n, v in last.items()}}
