import test from "node:test";
import assert from "node:assert/strict";
import {mountMotorPanel} from "../../web/assets/js/motor/panel.mjs";

class Element {
  constructor(dataset = {}) {
    this.dataset = dataset;
    this.listeners = new Map();
    this.textContent = "";
    this.innerHTML = "";
    this.value = "0";
    this.hidden = false;
    this.disabled = false;
    this.checked = false;
    this.classList = {toggle() {}};
  }
  addEventListener(name, callback) { this.listeners.set(name, callback); }
  hasAttribute() { return false; }
  querySelector() { return null; }
}

class AxisCard extends Element {
  constructor(id) {
    super({axis: String(id)});
    this.nodes = new Map();
  }
  querySelector(selector) {
    if (!this.nodes.has(selector)) this.nodes.set(selector, new Element());
    return this.nodes.get(selector);
  }
}

function harness() {
  const axes = [new AxisCard(1), new AxisCard(2)];
  const powerButtons = [new Element({motorPower: "true"}), new Element({motorPower: "false"})];
  const elements = new Map();
  const documentRef = {
    activeElement: null,
    querySelector(selector) {
      const match = selector.match(/\.axis\[data-axis="(\d+)"\]/);
      if (match) return axes.find(axis => axis.dataset.axis === match[1]);
      if (!elements.has(selector)) elements.set(selector, new Element());
      return elements.get(selector);
    },
    querySelectorAll(selector) {
      if (selector === ".axis") return axes;
      if (selector === "[data-motor-power]") return powerButtons;
      return [];
    },
    addEventListener() {},
  };
  const windowRef = {addEventListener() {}, confirm: () => true};
  const panel = mountMotorPanel({
    documentRef, windowRef,
    call: async () => ({status: "ok"}),
    apiClient: {getControlOwnerState: () => ({instanceId: "", clockOffsetKnown: false, legacyApiConfirmed: false})},
    runAction: async operation => operation(), isBusy: () => false, show() {},
  });
  return {axes, powerButtons, documentRef, panel};
}

test("motor controls stay locked after connectivity is lost", () => {
  const {axes, powerButtons, panel} = harness();
  panel.renderUnavailable();
  assert.match(axes[0].querySelector(".state").innerHTML, /無法連線/);
  for (const selector of ["[data-speed]", "[data-enable]", "[data-disable]", "[data-stop]", "[data-zero]"]) {
    assert.equal(axes[0].querySelector(selector).disabled, true, selector);
  }
  assert.ok(powerButtons.every(button => button.disabled));
});

test("live polling preserves a slider while it is being edited, then restores accepted command", () => {
  const {axes, documentRef, panel} = harness();
  const card = axes[0];
  const slider = card.querySelector("[data-speed]");
  slider.value = "17";
  documentRef.activeElement = slider;
  const axis = {
    node_id: 1, online: true, can_enabled: true, speed_rpm: 100,
    platform_scale_configured: true, gear_reduction_ratio_motor_rev_per_platform_rev: 4,
    encoder_platform_angular_velocity_degrees_per_second: 0, encoder_velocity_state: "valid",
    encoder_absolute_value: 1, encoder_absolute_max: 16383, encoder_turn_carry: 0,
    encoder_cumulative_degrees: 0, raw_encoder_counts: 1, angle_error_degrees: 0,
    zero_relative_degrees: 0, platform_zero_relative_degrees: 0,
  };
  const status = {
    motor_power: {enabled: true}, status_age_seconds: 0,
    axes: [axis], safety: {axes: {1: {active: true}}, motion_health: {1: {last_requested_speed_rpm: 100}}},
    motion_control: {axes: {}},
  };

  panel.render(status);
  assert.equal(slider.value, "17");
  assert.equal(slider.disabled, false);
  documentRef.activeElement = null;
  panel.render(status);
  assert.notEqual(slider.value, "17");
});
