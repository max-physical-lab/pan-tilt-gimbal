"""Fan GPIO, PWM and tachometer constants."""

from __future__ import annotations

import threading
from pathlib import Path

from gimbalctl.hardware.fan_pins import NIDEC_PWM_PERIOD_NS, load_fan_pins


PINS = load_fan_pins()
FAN_GPIO = PINS.cpu_fan
NIDEC_PWM_GPIO = PINS.nidec_pwm
NIDEC_POWER_GPIO = PINS.nidec_power_gate
NIDEC_TACH_GPIO = PINS.nidec_tach
DS18B20_GPIO = PINS.nidec_probes
DEFAULT_OUTPUT_MODE = "gpio_on_off"
PWM_ROOT = Path("/sys/class/pwm")
PWM_PERIOD_NS = NIDEC_PWM_PERIOD_NS
W1_DEVICES_ROOT = Path("/sys/bus/w1/devices")
NIDEC_TACH_PULSES_PER_REVOLUTION = 1
# Bench result: the fan's blue PWM input follows a 10 Hz open-drain PWM linearly and FG stays clean;
# push-pull hardware PWM edges couple into FG. The speed-control mode lives in fan_pins.
NIDEC_SPEED_CONTROL_MODES = ("gate_pwm", "pwm_wire", "on_off")
NIDEC_GATE_PWM_HZ_CHOICES = (500, 1000, 2000, 5000, 10000, 20000, 25000)
NIDEC_GATE_PWM_HZ = 20000
HARDWARE_PWM_DRIVER = "bcm2835-pwm"
GPIO_OPEN_DRAIN_FLAGS = 0x6
TACH_WINDOW_SECONDS = 2.0
TACH_EVENT_BUFFER = 4096  # the 16-event kernel default overflows near 600 Hz and halves the reading
_HARDWARE_PWM_LOCK = threading.Lock()
