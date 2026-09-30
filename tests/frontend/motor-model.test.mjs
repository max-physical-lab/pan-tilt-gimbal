import test from "node:test";
import assert from "node:assert/strict";
import {
  encoderPositionDegrees, motorDegreesToPlatformDegrees, motorRpmToPlatformDegreesPerSecond,
  observeEncoderMotion, rpmToSlider, sliderToRpm,
} from "../../web/assets/js/motor/model.mjs";

test("motor scale maps platform angle and angular velocity through configured gearing", () => {
  const axis = {platform_scale_configured: true, gear_reduction_ratio_motor_rev_per_platform_rev: 4,
    platform_angle_degrees: 90};
  assert.equal(motorDegreesToPlatformDegrees(axis, 360), 90);
  assert.equal(motorRpmToPlatformDegreesPerSecond(axis, 60), 90);
  assert.equal(encoderPositionDegrees(axis), 90);
  assert.equal(encoderPositionDegrees({...axis, platform_scale_configured: false}), null);
});

test("speed slider is symmetric, bounded, and reversible", () => {
  assert.equal(sliderToRpm(0), 0);
  assert.equal(sliderToRpm(1000), 1500);
  assert.equal(sliderToRpm(-1000), -1500);
  for (const rpm of [-1500, -1000, -100, 0, 100, 1000, 1500]) {
    assert.ok(Math.abs(sliderToRpm(rpmToSlider(rpm)) - rpm) <= 7);
  }
});

test("encoder observation only consumes fresh powered axis snapshots", () => {
  const axis = {node_id: 1, platform_scale_configured: true,
    gear_reduction_ratio_motor_rev_per_platform_rev: 4, platform_angle_degrees: 20, online: true};
  const samples = new Map();
  const now = 50_000;
  const observation = observeEncoderMotion(axis, true, 0.1, false, samples, now);
  assert.equal(observation.state, "warming");
  const stale = observeEncoderMotion(axis, true, 5, false, samples, now + 100);
  assert.equal(stale.state, "unavailable");
  assert.equal(samples.has(1), false);
});
