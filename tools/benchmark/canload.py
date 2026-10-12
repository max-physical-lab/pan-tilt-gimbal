"""CAN bus occupation (share of the 500 kbit/s the frames on the wire take), built from the frames the run recorded.

The bus cannot be tapped (the CANable is claimed by the control runtime), so the occupation is accounted frame by
frame from rows that carry the Pi's own timestamps, with the MKS protocol's frame lengths:

  F5 position write (Pi -> servo)       8 data bytes   one per F5 command row (path writes and hold writes)
  encoder auto-return (servo -> Pi)     8 data bytes   one per encoder row

The servos do not answer F5 (response mode 0x8C "none", set once and kept in their flash, docs/gimbal-can.md), so there
is no reply class. Background traffic (periodic polls, setup) is not in the rows and is left out; at rest the runtime's
receive counter puts it near 1 % of the bus. A standard-ID data frame is 47 + 8n bits without stuffing; stuffing adds at
most one bit per four bits of the stuffed part (34 + 8n bits), so every figure comes as nominal (no stuffing) and worst case.

The runtime's own frame counters (cumulative, from the status page) are kept in the record only to cross-check the
bookkeeping: they must agree with the number of F5 rows.
"""

from __future__ import annotations

from typing import Any

import numpy as np

BITRATE_BPS = 500_000
WINDOW_S = 0.1  # occupation is a share of time: averaged over 0.1 s, i.e. 20 F5 and 25 auto-return frames per axis
STEP_S = 0.01
F5_BYTES = AUTO_RETURN_BYTES = 8
CLASSES = ("f5_write", "auto_return")
LABELS = {"f5_write": "F5 write", "auto_return": "encoder auto-return"}


def frame_bits(data_bytes: int, *, worst_case: bool = False) -> int:
    """Bits one standard-ID CAN data frame occupies on the wire, interframe space included."""
    bits = 47 + 8 * data_bytes
    return bits + (34 + 8 * data_bytes - 1) // 4 if worst_case else bits


def _counts(times: np.ndarray, low: np.ndarray, high: np.ndarray) -> np.ndarray:
    return (np.searchsorted(times, high, side="right") - np.searchsorted(times, low, side="right")).astype(float)


def analyze(record: dict[str, Any], t0: float, duration: float, series: dict[str, Any]) -> tuple[dict[str, Any], dict[str, Any]] | None:
    """(summary, series) of the occupation over the run, or None when the record has no rows to account."""
    enc = [t for t in series["enc_t"].values() if len(t)]
    cmd = [t for t in series["cmd_t"].values() if len(t)]
    if not enc or not cmd:
        return None
    times = {"f5_write": np.sort(np.concatenate(cmd)), "auto_return": np.sort(np.concatenate(enc))}
    size = {"f5_write": F5_BYTES, "auto_return": AUTO_RETURN_BYTES}
    first, last = min(times["auto_return"][0], times["f5_write"][0]), max(times["auto_return"][-1], times["f5_write"][-1])
    centre = np.arange(first + WINDOW_S / 2, last - WINDOW_S / 2, STEP_S)
    low, high = centre - WINDOW_S / 2, centre + WINDOW_S / 2
    count = {name: _counts(times[name], low, high) for name in CLASSES}

    def share(name: str, worst: bool) -> np.ndarray:
        return count[name] * frame_bits(size[name], worst_case=worst) / (BITRATE_BPS * WINDOW_S) * 100.0

    nominal = {name: share(name, False) for name in CLASSES}
    total_nominal, total_worst = sum(nominal.values()), sum(share(name, True) for name in CLASSES)
    out = {"t": centre, "nominal": nominal, "total_nominal": total_nominal, "total_worst": total_worst}

    def window(mask: np.ndarray) -> dict[str, Any] | None:
        if not mask.any():
            return None
        return {
            "nominal_pct_mean": round(float(total_nominal[mask].mean()), 2), "nominal_pct_peak": round(float(total_nominal[mask].max()), 2),
            "worst_case_pct_mean": round(float(total_worst[mask].mean()), 2), "worst_case_pct_peak": round(float(total_worst[mask].max()), 2),
            "nominal_pct_mean_by_frame": {name: round(float(nominal[name][mask].mean()), 2) for name in CLASSES},
            "frames_per_s": {name: round(float(count[name][mask].mean() / WINDOW_S), 1) for name in CLASSES},
        }

    summary = {
        "bitrate_bps": BITRATE_BPS, "window_s": WINDOW_S,
        "model_data_bytes": size,
        "rest": window(high < -0.05),  # before the path: auto-return alone
        "path": window((low >= 0.0) & (high <= duration)),
        "counter_check": _counter_check(record, int(sum(len(t) for t in cmd))),
    }
    return summary, out


def _counter_check(record: dict[str, Any], f5_rows: int) -> dict[str, Any] | None:
    """The runtime's cumulative F5 counter between the first and last read against the F5 path rows the run recorded."""
    reads = record.get("can_counters") or []
    if len(reads) < 2:
        return None
    first, last = reads[0], reads[-1]
    path_rows = sum(1 for node in record["commands"].values() for row in node if row.get("path_id"))
    hold_rows = sum(1 for node in record["commands"].values() for row in node if row.get("hold"))
    return {
        "f5_stream_frames_counter": last["f5_stream_frames"] - first["f5_stream_frames"], "f5_path_rows": path_rows,
        "relayed_frames_counter": last["relayed_frames"] - first["relayed_frames"], "hold_rows": hold_rows, "f5_rows_total": f5_rows,
        "rx_frames_counter": last["rx_frames"] - first["rx_frames"],
        "rx_errors_counter": last.get("rx_errors", 0) - first.get("rx_errors", 0),
        "rx_invalid_counter": last.get("rx_invalid", 0) - first.get("rx_invalid", 0),
        "adapter_bell_counter": last.get("adapter_bell", 0) - first.get("adapter_bell", 0),
    }
