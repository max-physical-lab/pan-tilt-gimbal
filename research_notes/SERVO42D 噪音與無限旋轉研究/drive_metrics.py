#!/usr/bin/env python3
"""Position-domain drive metrics per path, from prodcheck.py style raw JSON (counts, recv, f5_started, cmd_pos).

  uv run --with numpy python drive_metrics.py raw_LABEL.json --axis 1 [--dt 0.005] [--csv out.csv]
  uv run --with numpy python drive_metrics.py --selftest

Input schema (what scratchpad/prodcheck.py writes): {"1": [path, ...], "2": [...]}, path = {
  "counts": raw 0x35 counts (motor encoder, 16384/rev), "recv": host monotonic receive times,
  "f5_started": F5 write_started monotonic times, "cmd_pos": F5 target platform degrees (same length as f5_started)}.

Per path it reports (platform degrees unless noted):
  align_lag_ms / gain   least-squares alignment of encoder position to the commanded position
  track_rms_mdeg        RMS of the aligned residual (includes slow tracking error)
  hp8_rms_mdeg          residual RMS above 8 Hz after cubic detrend  <- primary smoothness metric
  band10_40_rms_mdeg    residual RMS in 10-40 Hz
  resid_jerk_rms        RMS of d^3/dt^3 of the 8-60 Hz residual (deg/s^3); compare quant_jerk_floor
  stall_frac            fraction of moving samples (|v_ref| > 30 % of peak) with |v_enc| < 25 % of |v_ref|
  timing: dt_p50/p90/max_ms, bunch_frac (dt < 0.4 nominal), span_err_ms (recv span minus index span)
  f5 wire: f5_gap_p50/p90/max_ms, f5_holes (gaps >= 1.5 x the median gap)
Time base: index-linear (t0 + i*dt) by default because the drive's timer spaces the frames; the path is
flagged timebase_suspect when |span_err| > 2.5 dt, in which case use --timebase recv.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys

import numpy as np

COUNTS_PER_REV = 16384.0
GEAR = {"1": 6.0, "2": 4.0}


def _hp(x, dt, f_lo, f_hi=None):
    s = np.fft.rfft(x)
    f = np.fft.rfftfreq(len(x), dt)
    m = f >= f_lo
    if f_hi:
        m &= f <= f_hi
    return np.fft.irfft(np.where(m, s, 0), len(x)), f, s


def _deriv(x, dt, order, f_lo, f_hi):
    s = np.fft.rfft(x)
    f = np.fft.rfftfreq(len(x), dt)
    m = (f >= f_lo) & (f <= f_hi)
    return np.fft.irfft(np.where(m, s * (2j * np.pi * f) ** order, 0), len(x))


def analyse_path(p, gear, dt, timebase="index"):
    c = np.asarray(p["counts"], float)
    recv = np.asarray(p["recv"], float)
    fs_ = np.asarray(p["f5_started"], float)
    cp = np.asarray(p["cmd_pos"], float)
    deg = c / COUNTS_PER_REV * 360.0 / gear
    n = len(deg)
    te = recv[0] + np.arange(n) * dt if timebase == "index" else recv
    d_recv = np.diff(recv)
    out = {"n": n}
    out["span_err_ms"] = float(((recv[-1] - recv[0]) - (n - 1) * dt) * 1e3)
    out["timebase_suspect"] = bool(abs(out["span_err_ms"]) > 2.5 * dt * 1e3)
    out.update(dt_p50_ms=float(np.median(d_recv) * 1e3), dt_p90_ms=float(np.percentile(d_recv, 90) * 1e3),
               dt_max_ms=float(d_recv.max() * 1e3), bunch_frac=float(np.mean(d_recv < 0.4 * dt)))
    g = np.diff(fs_) * 1e3
    if len(g):
        out.update(f5_gap_p50_ms=float(np.median(g)), f5_gap_p90_ms=float(np.percentile(g, 90)),
                   f5_gap_max_ms=float(g.max()), f5_holes=int(np.sum(g >= 1.5 * np.median(g))))
    best = None
    for lag in np.arange(-0.08, 0.12, 0.001):
        ci = np.interp(te - lag, fs_, cp)
        m = (te - lag > fs_[0]) & (te - lag < fs_[-1])
        if m.sum() < 30:
            continue
        A = np.vstack([ci[m], np.ones(m.sum())]).T
        coef = np.linalg.lstsq(A, deg[m], rcond=None)[0]
        r = deg[m] - A @ coef
        rms = float(np.sqrt(np.mean(r**2)))
        if best is None or rms < best[0]:
            best = (rms, lag, coef[0], r, m, ci[m] * coef[0])
    rms, lag, gain, r, m, ref = best
    out.update(align_lag_ms=float(lag * 1e3), gain=float(gain), track_rms_mdeg=rms * 1e3)
    k = np.arange(len(r))
    r0 = r - np.polyval(np.polyfit(k, r, 3), k)  # cubic detrend limits spectral leakage of slow tracking error
    hp, _, _ = _hp(r0, dt, 8.0)
    out["hp8_rms_mdeg"] = float(np.sqrt(np.mean(hp**2)) * 1e3)
    b, _, _ = _hp(r0, dt, 10.0, 40.0)
    out["band10_40_rms_mdeg"] = float(np.sqrt(np.mean(b**2)) * 1e3)
    j = _deriv(r0, dt, 3, 8.0, 60.0)
    out["resid_jerk_rms"] = float(np.sqrt(np.mean(j**2)))
    # near-stall: finite-difference velocities (a spectral derivative of a non-periodic ramp rings; see notes)
    pos = deg[m]
    sm = np.convolve(np.pad(pos, 2, mode="edge"), np.ones(3) / 3, mode="same")[2:-2]  # 3-point (15 ms) smoothing
    v_enc = np.gradient(sm, dt)
    v_ref = np.gradient(ref, dt)
    mid = slice(int(0.1 * len(pos)), int(0.9 * len(pos)))
    moving = np.abs(v_ref[mid]) > 0.3 * np.max(np.abs(v_ref))
    stall = (np.abs(v_enc[mid]) < 0.25 * np.abs(v_ref[mid])) & moving
    out["stall_frac"] = float(stall.sum() / max(1, moving.sum()))
    out["peak_dps"] = float(np.max(np.abs(v_ref)))
    return out


def quant_jerk_floor(gear, dt):
    q = 360.0 / COUNTS_PER_REV / gear
    return q / np.sqrt(12) * np.sqrt(20) / dt**3  # 3rd difference of white quantisation noise: var = 20 sigma^2


def selftest() -> int:
    rng = np.random.default_rng(5)
    dt, gear = 0.005, 6.0
    ok = True
    for amp_mdeg in (0.0, 60.0, 150.0):
        tt = np.arange(0, 0.62, 0.0005)
        T = 0.5
        s = np.clip((tt - 0.05) / T, 0, 1)
        plan = 40.0 * (10 * s**3 - 15 * s**4 + 6 * s**5)  # min-jerk 40 deg in 0.5 s
        n = 120
        te = 0.001 + np.arange(n) * dt
        ripple = amp_mdeg / 1e3 * np.sin(2 * np.pi * 25 * te)
        truth_pos = np.interp(te - 0.015, tt, plan) + ripple  # drive lags the command by 15 ms
        counts = np.round((truth_pos + 57.87) * gear / 360 * COUNTS_PER_REV)
        recv = 1000.0 + te + np.abs(rng.normal(0, 0.0015, n))  # USB delivery jitter
        recv = np.maximum.accumulate(recv)
        f5t = 1000.0 + tt[::4]
        path = {"counts": counts.tolist(), "recv": recv.tolist(), "f5_started": f5t.tolist(), "cmd_pos": plan[::4].tolist()}
        o = analyse_path(path, gear, dt)
        expect = amp_mdeg / np.sqrt(2)
        quant = 360 / COUNTS_PER_REV / gear / np.sqrt(12) * 1e3
        good = abs(o["hp8_rms_mdeg"] - np.hypot(expect, quant)) < max(8.0, 0.2 * expect) and abs(o["align_lag_ms"] - (15 + 0)) < 25
        ok &= good
        print(f"[amp {amp_mdeg:>5.0f} mdeg] hp8_rms {o['hp8_rms_mdeg']:.1f} mdeg (expect ~{np.hypot(expect, quant):.1f}), "
              f"lag {o['align_lag_ms']:.0f} ms, gain {o['gain']:.3f}, band10_40 {o['band10_40_rms_mdeg']:.1f}, "
              f"resid_jerk {o['resid_jerk_rms']:.3g} deg/s^3, stall {o['stall_frac']:.3f}   {'PASS' if good else 'FAIL'}")
    print(f"quantisation jerk floor (raw 3rd difference): 5 ms {quant_jerk_floor(6.0, 0.005):.3g}, 2 ms {quant_jerk_floor(6.0, 0.002):.3g} deg/s^3")
    print("SELFTEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("raw", nargs="?")
    ap.add_argument("--axis", default="1")
    ap.add_argument("--dt", type=float, default=0.005, help="auto-return period in seconds")
    ap.add_argument("--timebase", choices=("index", "recv"), default="index")
    ap.add_argument("--csv")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args(argv)
    if a.selftest:
        return selftest()
    d = json.load(open(a.raw))
    rows = [analyse_path(p, GEAR[a.axis], a.dt, a.timebase) for p in d[a.axis]]
    keys = list(rows[0])
    print("\t".join(keys))
    for r in rows:
        print("\t".join(f"{r[k]:.4g}" if isinstance(r[k], float) else str(r[k]) for k in keys))
    hp = np.array([r["hp8_rms_mdeg"] for r in rows])
    print(f"# hp8_rms_mdeg median {np.median(hp):.1f} p90 {np.percentile(hp, 90):.1f} max {hp.max():.1f}; "
          f"quant jerk floor {quant_jerk_floor(GEAR[a.axis], a.dt):.3g} deg/s^3; suspect timebase paths: {sum(r['timebase_suspect'] for r in rows)}")
    if a.csv:
        with open(a.csv, "w", newline="") as fh:
            w = csv.DictWriter(fh, keys)
            w.writeheader()
            w.writerows(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main())
