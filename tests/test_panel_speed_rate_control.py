from __future__ import annotations

from pathlib import Path
import re
import shutil
import subprocess

import pytest


ROOT = Path(__file__).parents[1]


def test_panel_rad_s_slider_mapping_is_an_exact_inverse_including_minimum_step() -> None:
    node = shutil.which("node")
    if node is None:
        pytest.skip("Node.js is required to exercise the panel's JavaScript conversion")
    html = (ROOT / "web" / "gimbal_panel.html").read_text(encoding="utf-8")
    match = re.search(
        r"const MAX_SPEED_RPM = 1500;(?P<functions>.*?)function commandSpeedLabel",
        html,
        re.DOTALL,
    )
    assert match is not None
    script = "\n".join(
        (
            "const latestAxisStatus = new Map();",
            "const finiteNumber = value => typeof value === 'number' && Number.isFinite(value) ? value : null;",
            "const MAX_SPEED_RPM = 1500;" + match.group("functions").split("function commandSpeedLabel")[0],
            "const assert = require('node:assert/strict');",
            "for (const axis of [1, 2]) {",
            "  assert.equal(radSToSlider(0, axis), 0);",
            "  const minRate = 2 * Math.PI / (60 * speedRatio(axis));",
            "  assert.equal(radSToSlider(minRate, axis), 1);",
            "  assert.equal(radSToSlider(-minRate, axis), -1);",
            "  for (let raw = -1000; raw <= 1000; raw += 1) {",
            "    if (raw === 0) continue;",
            "    assert.equal(radSToSlider(sliderToRadS(raw, axis), axis), raw);",
            "  }",
            "}",
        )
    )
    subprocess.run([node, "-e", script], check=True, capture_output=True, text=True)
