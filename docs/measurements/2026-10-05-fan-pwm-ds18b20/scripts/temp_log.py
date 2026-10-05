import time
import glob
import json
import datetime
import subprocess

N = 600
rows = []
t0 = time.time()
meta = dict(
    started=datetime.datetime.now().isoformat(timespec="seconds"),
    rate_hz=1,
    n=N,
    pinctrl16=subprocess.check_output(["pinctrl", "get", "16"]).decode().strip(),
)
for i in range(N):
    ts = time.time()
    st = "ok"
    v = None
    err = ""
    try:
        p = glob.glob("/sys/bus/w1/devices/28-*/w1_slave")
        if not p:
            st = "no_device"
        else:
            lines = open(p[0]).read().strip().splitlines()
            if len(lines) < 2:
                st = "empty"
            elif not lines[0].endswith("YES"):
                st = "crc"
                err = lines[0]
            else:
                v = int(lines[1].split("t=")[1]) / 1000
            if v == 85.0:
                st = "power_on_reset"
                v = None
    except Exception as e:
        st = "exception"
        err = repr(e)
    rows.append(dict(i=i, t=round(ts - t0, 2), status=st, temp_c=v, err=err))
    time.sleep(max(0, t0 + i + 1 - time.time()))
meta["finished"] = datetime.datetime.now().isoformat(timespec="seconds")
json.dump(dict(meta=meta, rows=rows), open("/tmp/templog.json", "w"))
