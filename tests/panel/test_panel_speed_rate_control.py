from __future__ import annotations

from pathlib import Path
import re
import shutil
import subprocess

import pytest


ROOT = Path(__file__).parents[2]


def test_panel_rad_s_slider_mapping_is_an_exact_inverse_including_minimum_step() -> None:
    node = shutil.which("node")
    if node is None:
        pytest.skip("Node.js is required to exercise the panel's JavaScript conversion")
    speed_math = (ROOT / "web" / "motor" / "speed-math.mjs").read_text(encoding="utf-8")
    slider_to_rad_s = re.search(
        r"export function sliderToRadS\(.*?\n\}",
        speed_math,
        re.DOTALL,
    )
    rad_s_to_slider = re.search(
        r"export function radSToSlider\(.*?\n\}",
        speed_math,
        re.DOTALL,
    )
    assert slider_to_rad_s is not None
    assert rad_s_to_slider is not None
    script = "\n".join(
        (
            "const assert = require('node:assert/strict');",
            "const MAX_SPEED_RPM = 1500;",
            "const SLIDER_MAX = 1000;",
            "const CURVE = 4;",
            "function maxRate(ratio) { return (MAX_SPEED_RPM * 2 * Math.PI) / (60 * ratio); }",
            "function minRate(ratio) { return (2 * Math.PI) / (60 * ratio); }",
            slider_to_rad_s.group(0).replace("export function", "function"),
            rad_s_to_slider.group(0).replace("export function", "function"),
            "const gearRatios = { 1: 6, 2: 4 };",
            "for (const axis of [1, 2]) {",
            "  const ratio = gearRatios[axis];",
            "  assert.equal(sliderToRadS(0, ratio), 0);",
            "  const minRateVal = minRate(ratio);",
            "  assert.equal(radSToSlider(minRateVal, ratio), 1);",
            "  assert.equal(radSToSlider(-minRateVal, ratio), -1);",
            "  for (let raw = -1000; raw <= 1000; raw += 1) {",
            "    if (raw === 0) continue;",
            "    assert.equal(radSToSlider(sliderToRadS(raw, ratio), ratio), raw);",
            "  }",
            "}",
        )
    )
    subprocess.run([node, "-e", script], check=True, capture_output=True, text=True)
