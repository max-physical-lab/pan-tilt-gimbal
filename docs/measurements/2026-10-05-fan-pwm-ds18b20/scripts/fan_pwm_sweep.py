import lgpio
import time
import json
import glob
import subprocess
import statistics as st
import datetime

PWM, FG, FREQ, SETTLE, NWIN = 20, 21, 1000, 4, 7
duties = [0, 2, 4, 6, 8, 10, 12.5, 15, 17.5, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100]


def temp():
    try:
        p = glob.glob("/sys/bus/w1/devices/28-*/w1_slave")[0]
        r = open(p).read().strip().splitlines()[-1]
        return int(r.split("t=")[1]) / 1000
    except Exception:
        return None


def cpu():
    try:
        return float(subprocess.check_output(["vcgencmd", "measure_temp"]).decode().split("=")[1].split("'")[0])
    except Exception:
        return None


h = lgpio.gpiochip_open(0)
cnt = [0]


def cb(chip, gpio, level, tick):
    cnt[0] += 1


lgpio.gpio_claim_alert(h, FG, lgpio.RISING_EDGE, lgpio.SET_PULL_UP)
cbk = lgpio.callback(h, FG, lgpio.RISING_EDGE, cb)
lgpio.gpio_claim_output(h, PWM, 1, lgpio.SET_OPEN_DRAIN)
rows = []
log = open("/tmp/sweep10.jsonl", "w")


def point(direction, d, seq):
    lgpio.tx_pwm(h, PWM, FREQ, d)
    time.sleep(SETTLE - 1.0)
    t_amb = temp()  # one read during settle (blocks ~0.75 s)
    time.sleep(0.25)
    xs = []
    t0 = time.time()
    for _ in range(NWIN):
        cnt[0] = 0
        ta = time.time()
        time.sleep(1.0)
        xs.append(cnt[0] / (time.time() - ta))
    r = dict(
        seq=seq,
        dir=direction,
        duty=d,
        mean=st.mean(xs),
        sd=st.stdev(xs),
        raw=xs,
        t_start=datetime.datetime.fromtimestamp(t0).isoformat(timespec="seconds"),
        sensor_c=t_amb,
        cpu_c=cpu(),
    )
    rows.append(r)
    log.write(json.dumps(r) + "\n")
    log.flush()
    return r


meta = dict(
    freq_hz=FREQ,
    settle_s=SETTLE,
    windows=NWIN,
    window_s=1.0,
    started=datetime.datetime.now().isoformat(timespec="seconds"),
    method="lgpio software PWM, GPIO20 open-drain; FG on GPIO21 rising edges, internal pull-up",
)
lgpio.tx_pwm(h, PWM, FREQ, 0)
time.sleep(6)
seq = 0
for direction, order in (("up", duties), ("down", duties[::-1])):
    for d in order:
        seq += 1
        point(direction, d, seq)
lgpio.tx_pwm(h, PWM, FREQ, 100)
time.sleep(0.2)
cbk.cancel()
lgpio.gpio_free(h, PWM)
lgpio.gpiochip_close(h)
meta["finished"] = datetime.datetime.now().isoformat(timespec="seconds")
json.dump(dict(meta=meta, rows=rows), open("/tmp/sweep10.json", "w"))
subprocess.run(["pinctrl", "set", "20", "ip", "pn"])
