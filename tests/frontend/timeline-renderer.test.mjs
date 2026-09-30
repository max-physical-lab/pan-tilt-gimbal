import test from "node:test";
import assert from "node:assert/strict";
import {renderTimelineSvg} from "../../web/assets/js/telemetry/timeline-renderer.mjs";

test("timeline normalizes small movement and keeps real outliers inspectable", () => {
  const now = 100_000;
  const history = {
    series: {
      gyro_x_dps: [
        {timestamp_ms: now - 4000, value: 1.01},
        {timestamp_ms: now - 3000, value: 1.03},
        {timestamp_ms: now - 2000, value: 1.02},
        {timestamp_ms: now - 1000, value: 1.04},
        {timestamp_ms: now, value: 25},
      ],
    },
    events: [],
  };
  const {svg} = renderTimelineSvg(history, {windowSeconds: 10, endMs: now});
  assert.match(svg, /實際範圍 1\.010 至 25\.000°\/s/);
  assert.match(svg, /timeline-outlier/);
  assert.match(svg, /25\.00°\/s/);
});

test("timeline does not turn null motor samples into fabricated zero-speed marks", () => {
  const now = 100_000;
  const trace = {
    server_timestamp: new Date(now).toISOString(),
    server_monotonic: 10,
    platform_scale_configured: true,
    gear_reduction_ratio_motor_rev_per_platform_rev: 4,
    samples: [{
      kind: "encoder", status: "ok", monotonic: 10,
      platform_degrees_per_second: null, encoder_rpm: null,
    }],
  };
  const {svg} = renderTimelineSvg({series: {}, events: []}, {
    windowSeconds: 10, endMs: now, motorTrace: trace,
  });
  assert.match(svg, /此短期 RAM 區間無資料/);
  assert.doesNotMatch(svg, /<path d="M/);
  assert.doesNotMatch(svg, /<circle cx=/);
});

test("timeline uses real platform velocity when present and labels its shared window", () => {
  const now = 100_000;
  const trace = {
    server_timestamp: new Date(now).toISOString(),
    server_monotonic: 10,
    platform_scale_configured: true,
    gear_reduction_ratio_motor_rev_per_platform_rev: 4,
    samples: [
      {kind: "encoder", status: "ok", monotonic: 9.9, platform_degrees_per_second: 2.5, encoder_rpm: 10},
      {kind: "encoder", status: "ok", monotonic: 10, platform_degrees_per_second: 3.5, encoder_rpm: 14},
    ],
  };
  const {svg} = renderTimelineSvg({series: {}, events: []}, {
    windowSeconds: 10, endMs: now, motorTrace: trace, motorAxisId: 1,
  });
  assert.match(svg, /水平馬達追蹤 · RAM 0s · °\/s/);
  assert.match(svg, /stroke="#79a7ff"/);
});

test("timeline marks missing event sequences separately from real events", () => {
  const now = 100_000;
  const {svg, events} = renderTimelineSvg({series: {}, events: [], gaps: [{
    timestamp_ms: now - 1000,
    timestamp_utc: new Date(now - 1000).toISOString(),
    reason: "event_sequence_gap",
    source: "events",
    from_sequence: 2,
    to_sequence: 257,
    timestamp_kind: "next_observed_event",
  }]}, {windowSeconds: 10, endMs: now});

  assert.match(svg, /timeline-gap/);
  assert.match(svg, /缺少事件序號 2–257/);
  assert.equal(events.length, 1);
  assert.equal(events[0].is_gap, true);
  assert.equal(events[0].details.from_sequence, 2);
});
