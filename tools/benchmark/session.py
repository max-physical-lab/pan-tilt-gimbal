"""Load a recorded run into numpy arrays on one clock and in platform degrees (offline; needs numpy)."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from benchmark.port import AXES, COUNTS_PER_MOTOR_REV, GEAR_RATIO, BenchmarkError
from benchmark.recorder import verify_manifest

MOTION_KIND = "raw_encoder_0x35_telemetry"
MIN_SIGN_CORRELATION = 0.5
DEPARTURE_DEG = 0.002  # the reference has left the captured pose once it is this far from it
MIN_REST_ROWS = 5


@dataclass
class Run:
    dir: Path
    meta: dict[str, Any]
    events: list[dict[str, Any]]
    enc: dict[int, tuple[np.ndarray, np.ndarray]]  # node -> (device time s, platform degrees relative to the rest baseline)
    cmd: dict[int, tuple[np.ndarray, np.ndarray]]  # node -> (device time s, commanded degrees)
    power_t: np.ndarray  # client clock
    power_w: dict[int, np.ndarray]
    client_minus_device_s: float
    warnings: list[str] = field(default_factory=list)

    @property
    def kind(self) -> str:
        return self.meta["kind"]

    def device_time(self, client_t: float) -> float:
        return client_t - self.client_minus_device_s

    def marks(self, label: str) -> list[dict[str, Any]]:
        return [e for e in self.events if e["label"] == label]


def _jsonl(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line]


def _departure(commands: list[dict[str, Any]]) -> float | None:
    moving = [r["monotonic"] for r in commands if abs(r["position_degrees"]) > DEPARTURE_DEG]
    return min(moving) if moving else None


def load(directory: Path | str, *, verify: bool = True) -> Run:
    directory = Path(directory)
    if verify:
        damaged = verify_manifest(directory)
        if damaged:
            raise BenchmarkError(f"{directory.name}: files changed since the run was sealed: {', '.join(damaged)}")
    meta = json.loads((directory / "run.json").read_text(encoding="utf-8"))
    events = _jsonl(directory / "events.jsonl")
    offset = meta.get("client_minus_device_s")
    warnings: list[str] = []
    if offset is None:
        offset = 0.0
        warnings.append("no clock offset recorded; client marks assumed to share the device clock")
    if meta.get("counts", {}).get("gap_rows"):
        warnings.append(f"{meta['counts']['gap_rows']} trace rows were dropped by the API ring before they were polled")
    if meta.get("outcome") != "completed":
        warnings.append(f"run outcome was {meta.get('outcome')!r}: {meta.get('reason')}")

    commands = _jsonl(directory / "commands.jsonl")
    departure = _departure(commands)  # device time the planned reference first leaves the captured pose
    enc: dict[int, tuple[np.ndarray, np.ndarray]] = {}
    for node in AXES:
        rows = [r for r in _jsonl(directory / "encoder.jsonl") if r["axis"] == node and r.get("sample_kind", MOTION_KIND) == MOTION_KIND]
        if not rows:
            raise BenchmarkError(f"{directory.name}: no 0x35 encoder rows for axis {node}")
        generations = {r.get("stream_generation") for r in rows}
        if len(generations) > 1:
            first = rows[0].get("stream_generation")
            rows = [r for r in rows if r.get("stream_generation") == first]
            warnings.append(f"axis {node}: encoder stream restarted mid-run; kept only generation {first}")
        t = np.array([r["monotonic"] for r in rows])
        degrees = np.array([r["raw_encoder_counts_0x35"] for r in rows], dtype=float) / COUNTS_PER_MOTOR_REV * 360.0 / GEAR_RATIO[node]
        # The runtime records 0x35 rows only once a path is running, so the rest baseline is the stretch between the
        # path start and the reference's first departure (the planner leaves a stationary pose smoothly).
        rest = (t < departure) if departure is not None else np.ones(t.size, dtype=bool)
        if rest.sum() < MIN_REST_ROWS:  # a very fast first move: the drive still lags the command, so the opening rows are at rest
            if t.size < MIN_REST_ROWS:
                raise BenchmarkError(f"{directory.name}: axis {node} has only {t.size} encoder rows")
            rest = np.arange(t.size) < MIN_REST_ROWS
        enc[node] = (t, degrees - float(np.median(degrees[rest])))

    cmd: dict[int, tuple[np.ndarray, np.ndarray]] = {}
    for node in AXES:
        rows = [r for r in commands if r["axis"] == node]
        cmd[node] = (np.array([r["monotonic"] for r in rows]), np.array([r["position_degrees"] for r in rows]))
    for node in AXES:  # the encoder's sign convention is fixed by the commands it followed, not assumed
        t, x = enc[node]
        ct, cx = cmd[node]
        if ct.size > 10:
            probe = np.interp(ct, t, x)
            if np.std(probe) > 0 and np.std(cx) > 0:
                corr = float(np.corrcoef(probe, cx)[0, 1])
                if abs(corr) < MIN_SIGN_CORRELATION:
                    warnings.append(f"axis {node}: encoder barely follows the commands (r={corr:.2f}); check frames and cabling")
                elif corr < 0:
                    enc[node] = (t, -x)
                    warnings.append(f"axis {node}: encoder sign inverted to match the command direction")

    power = _jsonl(directory / "power.jsonl")
    power_t = np.array([p["t"] for p in power])
    power_w = {node: np.array([p["watts"].get(str(node), np.nan) for p in power]) for node in AXES}
    return Run(directory, meta, events, enc, cmd, power_t, power_w, float(offset), warnings)
