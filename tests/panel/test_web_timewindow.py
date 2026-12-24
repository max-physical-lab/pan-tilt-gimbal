from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest
from waiting import LONGER_THAN_A_STOP

WEB = Path(__file__).parents[2] / "web"

SCRIPT = f"""
import assert from 'node:assert/strict';
const tw = await import('file://{WEB}/ui/controls.mjs');
const live = await import('file://{WEB}/cooling/live.mjs');

// log slider: ends map to the bounds and the mapping round-trips within one step
assert.equal(tw.positionToSeconds(0), tw.WINDOW_MIN_S);
assert.ok(Math.abs(tw.positionToSeconds(1000) - tw.WINDOW_MAX_S) < 1e-6);
for (const seconds of [5, 12, 30, 300, 1800, 3600]) {{
  const back = tw.positionToSeconds(tw.secondsToPosition(seconds));
  assert.ok(Math.abs(Math.log(back / seconds)) < 0.01, `${{seconds}} -> ${{back}}`);
}}
// equal slider steps are equal ratios, i.e. the scale is exponential
const a = tw.positionToSeconds(300) / tw.positionToSeconds(200);
const b = tw.positionToSeconds(800) / tw.positionToSeconds(700);
assert.ok(Math.abs(a - b) < 1e-9);

assert.equal(tw.spanLabel(45), '45 秒');
assert.equal(tw.spanLabel(300), '5 分');
assert.equal(tw.spanLabel(3600), '60 分');

// ticks are round steps ending at now, in minutes once the window is long
const short = tw.timeAxis(30);
assert.deepEqual(short.ticks.map(Math.abs), [0, 5, 10, 15, 20, 25, 30]);
const long = tw.timeAxis(3600);
assert.equal(long.format(-1800), '-30');
assert.match(long.label, /分/);

// thinning keeps short series untouched and bounds long ones; a gap-only bucket stays a gap
const samples = Array.from({{length: 36000}}, (_, i) => ({{t: i / 10, v: i < 100 ? null : i}}));
const thinned = tw.thin(samples, s => s.v, 600);
assert.equal(thinned.length, 600);
assert.equal(thinned[0].y, null);
assert.equal(tw.thin(samples.slice(0, 50), s => s.v).length, 50);

// mixed densities (sparse server history, then the dense live stream) keep their real time spacing
const mixed = [
  ...Array.from({{length: 900}}, (_, i) => ({{t: i * 4, v: 10}})),
  ...Array.from({{length: 3000}}, (_, i) => ({{t: 3600 + i * 0.1, v: 20}})),
];
const mixedThin = tw.thin(mixed, s => s.v, 600);
assert.ok(mixedThin.length <= 600);
assert.ok(mixedThin.every((p, i) => i === 0 || p.t > mixedThin[i - 1].t));
assert.equal(mixedThin.at(-1).y, 20); // the dense tail is not diluted by the sparse head

// a long silence (restart) becomes a gap, normal spacing does not
const gapped = tw.withGaps([{{t: 0, y: 1}}, {{t: 4, y: 1}}, {{t: 400, y: 1}}], 20);
assert.deepEqual(gapped.map(p => p.y), [1, 1, null, 1]);
assert.equal(tw.withGaps([{{t: 0, y: 1}}, {{t: 4, y: 1}}], 20).length, 2);

// temperature range: min span, and a curve line only once the data is near it
assert.deepEqual(live.temperatureRange([28, 28.2], {{start_temperature_c: 42, target_temperature_c: 50}}).map(Math.round), [26, 30]);
const near = live.temperatureRange([36, 37], {{start_temperature_c: 42, target_temperature_c: 50}});
assert.ok(near[1] >= 43 && near[1] < 50);
console.log('ok');
"""


@pytest.mark.skipif(shutil.which("node") is None, reason="node is required for the web module checks")
def test_time_window_and_cooling_chart_logic(tmp_path: Path) -> None:
    check = tmp_path / "check.mjs"
    check.write_text(SCRIPT, encoding="utf-8")
    result = subprocess.run(["node", str(check)], capture_output=True, text=True, timeout=LONGER_THAN_A_STOP, check=False)
    assert result.returncode == 0 and result.stdout.strip().endswith("ok"), result.stdout + result.stderr
