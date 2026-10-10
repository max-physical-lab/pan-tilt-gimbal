#!/usr/bin/env python3
"""Per-phase dB(A), band energy and spectral-line analysis of a gimbal-noise recording.

Run (never bare python):
  uv run --with numpy --with scipy python audio_analyze.py rec.wav --start 3.20 --end 3.72 \
      --phases accel=0:0.12,cruise=0.12:0.40,decel=0.40:0.52 --lines 100,200,500 --harmonics 4 \
      [--cal-wav cal94.wav --cal-spl 94 | --cal-offset-db X] [--png out.png] [--json out.json]
  uv run --with numpy --with scipy python audio_analyze.py rec.wav --auto-onset     # envelope onset/offset
  uv run --with numpy --with scipy python audio_analyze.py --selftest              # synthetic-signal test

Conventions
  * Samples are scaled to [-1, 1]. "dBFS" here is 10*log10(mean square), so a full-scale sine reads -3.01.
  * Without calibration, levels are "dBFS(A)": valid for A/B differences only if mic gain/position are unchanged.
    With --cal-wav (1 kHz calibrator, default 94 dB) or --cal-offset-db, levels are dB(A) SPL.
  * A-weighting is the IEC 61672 analytic curve applied zero-phase in the frequency domain (no bilinear warping).
  * Phase times are RELATIVE to motion start (given by --start or detected with --auto-onset).
  * Spectral lines: power in +-bw around f minus the mean PSD of two flanking bands; reported as the
    A-weighted line level and as prominence above the local floor.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np
from scipy import signal
from scipy.io import wavfile

EPS = 1e-30
OCTAVES = (63, 125, 250, 500, 1000, 2000, 4000, 8000)


# --------------------------------------------------------------------------- weighting / io
def a_weight_db(f: np.ndarray) -> np.ndarray:
    """IEC 61672 A-weighting in dB (0 dB at 1 kHz within 0.001 dB); -inf-safe at f=0."""
    f = np.asarray(f, dtype=float)
    f2 = f * f
    num = 12194.0**2 * f2 * f2
    den = (f2 + 20.6**2) * np.sqrt((f2 + 107.7**2) * (f2 + 737.9**2)) * (f2 + 12194.0**2)
    with np.errstate(divide="ignore"):
        out = 20 * np.log10(np.maximum(num / den, EPS)) + 2.0
    return np.where(f > 0, out, -200.0)


def read_wav(path: str, channel: int = 0) -> tuple[int, np.ndarray]:
    fs, data = wavfile.read(path)
    if data.dtype.kind == "i":
        data = data.astype(np.float64) / float(2 ** (8 * data.dtype.itemsize - 1))
    elif data.dtype.kind == "u":  # 8-bit unsigned
        data = (data.astype(np.float64) - 128.0) / 128.0
    else:
        data = data.astype(np.float64)
    if data.ndim == 2:
        data = data[:, min(channel, data.shape[1] - 1)]
    return int(fs), data - np.mean(data)


def a_weighted(x: np.ndarray, fs: int) -> np.ndarray:
    n = len(x)
    spec = np.fft.rfft(x)
    w = 10 ** (a_weight_db(np.fft.rfftfreq(n, 1.0 / fs)) / 20.0)
    return np.fft.irfft(spec * w, n)


def level_db(ms: float) -> float:
    return 10 * math.log10(max(ms, EPS))


# --------------------------------------------------------------------------- envelope / onset
def envelope_db(xa: np.ndarray, fs: int, win_s: float = 0.01) -> np.ndarray:
    n = max(1, int(round(win_s * fs)))
    ms = np.convolve(xa * xa, np.ones(n) / n, mode="same")
    return 10 * np.log10(ms + EPS)


def detect_motion(xa: np.ndarray, fs: int, baseline_s: float, onset_db: float, min_run_s: float = 0.03):
    """Return (start_s, end_s, baseline_db) from the A-weighted envelope; internal quiet gaps are ignored."""
    win_s = 0.01
    env = envelope_db(xa, fs, win_s)
    base_n = int(baseline_s * fs)
    baseline = float(np.median(env[: max(base_n, 1)]))
    above = env > baseline + onset_db
    run = max(1, int(min_run_s * fs))
    # a run counts only if it lasts min_run_s (remove shorter blips, e.g. a click)
    edges = np.diff(np.concatenate(([0], above.view(np.int8), [0])))
    starts, ends = np.where(edges == 1)[0], np.where(edges == -1)[0]
    keep = [(s, e) for s, e in zip(starts, ends) if e - s >= run]
    if not keep:
        raise RuntimeError("no motion detected: envelope never exceeded baseline+%.1f dB for %.0f ms" % (onset_db, min_run_s * 1e3))
    # a centred moving average smears a step by win/2 on each side: pull the edges back in
    return keep[0][0] / fs + win_s / 2, keep[-1][1] / fs - win_s / 2, baseline


# --------------------------------------------------------------------------- spectra
def welch_psd(x: np.ndarray, fs: int):
    nper = 1 << int(math.floor(math.log2(max(256, min(len(x), 0.2 * fs)))))
    nper = min(nper, len(x))
    f, p = signal.welch(x, fs=fs, window="hann", nperseg=nper, noverlap=nper // 2, detrend=False, scaling="density")
    return f, p, fs / nper


def band_levels(f, p, df, offset):
    w2 = 10 ** (a_weight_db(f) / 10.0)
    out = {}
    for fc in OCTAVES:
        m = (f >= fc / math.sqrt(2)) & (f < fc * math.sqrt(2))
        out[str(fc)] = round(level_db(float(np.sum(p[m] * w2[m]) * df)) + offset, 2) if m.any() else None
    return out


def line_levels(f, p, df, offset, freqs, bw_hz):
    bw = max(bw_hz, 2.5 * df)
    flank = max(30.0, 6 * df)
    res = []
    for f0 in freqs:
        if f0 + bw + df + flank >= f[-1] or f0 - bw - df - flank <= 0:
            res.append({"freq_hz": f0, "line_dBA": None, "prominence_db": None, "note": "outside analysable range"})
            continue
        m = np.abs(f - f0) <= bw
        fl = ((np.abs(f - f0) > bw + df) & (np.abs(f - f0) <= bw + df + flank))
        floor = float(np.mean(p[fl]))
        width = float(np.sum(m) * df)
        band = float(np.sum(p[m]) * df)
        excess = band - floor * width
        w2 = 10 ** (float(a_weight_db(np.array([f0]))[0]) / 10.0)
        res.append({
            "freq_hz": f0,
            "line_dBA": round(level_db(excess * w2) + offset, 2) if excess > 0 else None,
            "prominence_db": round(10 * math.log10(max(band / max(floor * width, EPS), EPS)), 2),
            "floor_PSD_dB_per_Hz": round(level_db(floor) + offset, 2),
        })
    return res


def expand_lines(base, harmonics, nyq, shaft_rpm, orders):
    lines = []
    for b in base:
        for k in range(1, harmonics + 1):
            if b * k < nyq * 0.9:
                lines.append(round(b * k, 3))
    if shaft_rpm and orders:
        lines += [round(o * shaft_rpm / 60.0, 3) for o in orders]
    return sorted(set(lines))


# --------------------------------------------------------------------------- calibration
def calibration_offset(path: str, spl: float) -> float:
    fs, x = read_wav(path)
    x = x[int(0.5 * fs): -int(0.5 * fs)] if len(x) > 2 * fs else x
    f, p, df = welch_psd(x, fs)
    m = (f >= 700) & (f <= 1400)
    return spl - level_db(float(np.sum(p[m]) * df))


# --------------------------------------------------------------------------- main analysis
def parse_phases(spec: str | None, start: float, end: float):
    if spec:
        out = {}
        for item in spec.split(","):
            name, rng = item.split("=")
            a, b = (float(v) for v in rng.split(":"))
            out[name.strip()] = (start + a, start + b)
        return out, "user"
    dur = end - start
    return {"accel": (start, start + 0.25 * dur), "cruise": (start + 0.25 * dur, start + 0.75 * dur),
            "decel": (start + 0.75 * dur, end)}, "default 25/50/25 split (set --phases from the planner timeline)"


def lamax_125ms(xa_seg: np.ndarray, fs: int) -> float:
    n = int(0.125 * fs)
    if len(xa_seg) < n:
        return level_db(float(np.mean(xa_seg**2)))
    ms = np.convolve(xa_seg**2, np.ones(n) / n, mode="valid")
    return level_db(float(ms.max()))


def analyse(x, fs, args, offset):
    xa = a_weighted(x, fs)
    res = {"fs": fs, "duration_s": round(len(x) / fs, 3), "unit": "dB(A) SPL" if args.calibrated else "dBFS(A)",
           "peak_abs": float(np.max(np.abs(x))), "warnings": []}
    if res["peak_abs"] >= 0.99:
        res["warnings"].append("clipping: peak >= 0.99 FS; lower the input gain and re-record")
    if fs < 32000:
        res["warnings"].append("fs < 32 kHz: bands above fs/2 not analysed")
    if args.auto_onset:
        start, end, base_env = detect_motion(xa, fs, args.baseline_s, args.onset_db)
        res["detected"] = {"start_s": round(start, 3), "end_s": round(end, 3), "baseline_env_dBFS_A": round(base_env, 2)}
    else:
        start, end = args.start, args.end
    phases, how = parse_phases(args.phases, start, end)
    res["motion"] = {"start_s": round(start, 3), "end_s": round(end, 3), "phase_definition": how}

    # background: pre-roll and post-roll windows free of motion
    bgs = []
    pre_end, post_start = start - 0.2, end + 0.5
    if pre_end - 0.0 > 0.3:
        bgs.append(xa[: int(pre_end * fs)][-int(args.bg_s * fs):])
    if len(x) / fs - post_start > 0.3:
        bgs.append(xa[int(post_start * fs):][: int(args.bg_s * fs)])
    bg_ms = float(np.mean(np.concatenate(bgs) ** 2)) if bgs else None
    bg_db = level_db(bg_ms) + offset if bg_ms else None
    res["background_LAeq"] = None if bg_db is None else round(bg_db, 2)
    if bg_db is None:
        res["warnings"].append("no background window: record >=1 s of silence before the move")

    lines = expand_lines(args.lines, args.harmonics, fs / 2, args.shaft_rpm, args.orders)
    res["phases"] = {}
    for name, (a, b) in phases.items():
        g = args.guard_s if (b - a) > 6 * args.guard_s else 0.0  # trim edges so neighbouring phases do not leak in
        i0, i1 = int(max(a + g, 0) * fs), int(min(b - g, len(x) / fs) * fs)
        if i1 - i0 < 256:
            res["phases"][name] = {"error": "segment shorter than 256 samples"}
            continue
        seg, sega = x[i0:i1], xa[i0:i1]
        ms = float(np.mean(sega**2))
        la = level_db(ms) + offset
        d = {"t0_s": round(a + g, 3), "t1_s": round(b - g, 3), "duration_s": round((i1 - i0) / fs, 3),
             "LAeq": round(la, 2), "LAmax_125ms": round(lamax_125ms(sega, fs) + offset, 2)}
        if bg_ms is not None:
            margin = la - bg_db
            d["margin_over_background_db"] = round(margin, 2)
            if margin >= 10:
                d["LAeq_bg_corrected"] = d["LAeq"]
            elif margin >= 3:
                d["LAeq_bg_corrected"] = round(level_db(ms - bg_ms) + offset, 2)
                d["note"] = "3-10 dB over background: energy-subtracted value; ISO 3744-style cut-off is 6 dB"
            else:
                d["LAeq_bg_corrected"] = None
                d["note"] = "<3 dB over background: not measurable in this room/mic"
            if margin < 6:
                res["warnings"].append(f"phase '{name}' only {margin:.1f} dB above background (<6 dB): unreliable")
        f, p, df = welch_psd(seg, fs)
        d["freq_resolution_hz"] = round(df, 2)
        d["band_LA_dB"] = band_levels(f, p, df, offset)
        d["lines"] = line_levels(f, p, df, offset, lines, args.line_bw)
        res["phases"][name] = d
    # differences relative to 'cruise' if present
    if "cruise" in res["phases"] and "LAeq" in res["phases"]["cruise"]:
        c = res["phases"]["cruise"]
        res["delta_vs_cruise"] = {}
        for name, d in res["phases"].items():
            if name == "cruise" or "LAeq" not in d:
                continue
            res["delta_vs_cruise"][name] = {
                "dLAeq_db": round(d["LAeq"] - c["LAeq"], 2),
                "dband_db": {k: (None if d["band_LA_dB"][k] is None or c["band_LA_dB"][k] is None
                                 else round(d["band_LA_dB"][k] - c["band_LA_dB"][k], 2)) for k in d["band_LA_dB"]},
            }
    if args.png:
        plot_png(args.png, x, fs, phases, lines)
    return res


def plot_png(path, x, fs, phases, lines):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed: add --with matplotlib to get the spectrogram PNG", file=sys.stderr)
        return
    f, t, s = signal.spectrogram(x, fs, window="hann", nperseg=2048, noverlap=1536, scaling="density")
    sdb = 10 * np.log10(s + EPS)
    fig, ax = plt.subplots(figsize=(11, 5))
    ax.pcolormesh(t, f, sdb, shading="auto", vmin=sdb.max() - 80, vmax=sdb.max())
    ax.set_ylim(0, min(4000, fs / 2))
    for name, (a, b) in phases.items():
        ax.axvline(a, color="w", lw=0.8)
        ax.text(a, 3800, name, color="w", fontsize=8)
    for fl in lines:
        if fl < 4000:
            ax.axhline(fl, color="r", lw=0.3, alpha=0.5)
    ax.set_xlabel("s")
    ax.set_ylabel("Hz")
    fig.savefig(path, dpi=130, bbox_inches="tight")


def print_summary(res):
    print(f"unit: {res['unit']}   fs={res['fs']}   duration={res['duration_s']} s   peak={res['peak_abs']:.3f}")
    print(f"motion: {res['motion']['start_s']} .. {res['motion']['end_s']} s ({res['motion']['phase_definition']})")
    print(f"background LAeq: {res['background_LAeq']}")
    for name, d in res["phases"].items():
        if "error" in d:
            print(f"[{name}] {d['error']}")
            continue
        print(f"[{name}] {d['t0_s']}..{d['t1_s']} s  LAeq={d['LAeq']}  LAmax125={d['LAmax_125ms']}  "
              f"margin={d.get('margin_over_background_db')}  df={d['freq_resolution_hz']} Hz")
        print("   bands(dBA):", " ".join(f"{k}:{v}" for k, v in d["band_LA_dB"].items()))
        for ln in d["lines"]:
            print(f"   line {ln['freq_hz']:>7.1f} Hz  {ln['line_dBA']} dBA  prominence {ln['prominence_db']} dB")
    for name, dd in res.get("delta_vs_cruise", {}).items():
        print(f"delta {name}-cruise: dLAeq={dd['dLAeq_db']} dB   bands: {dd['dband_db']}")
    for w in res["warnings"]:
        print("WARNING:", w)


# --------------------------------------------------------------------------- selftest
def selftest() -> int:
    fs, rng = 48000, np.random.default_rng(1)
    dur, t0 = 8.0, 2.0
    t = np.arange(int(dur * fs)) / fs
    sig_bg = 0.0005
    x = rng.normal(0, sig_bg, len(t))
    phases = {"accel": (2.0, 2.25, 0.02, [(200, 0.01), (500, 0.004), (100, 0.003)]),
              "cruise": (2.25, 3.75, 0.004, [(500, 0.001)]),
              "decel": (3.75, 4.0, 0.012, [(200, 0.005)])}
    truth = {}
    w2 = lambda f: 10 ** (float(a_weight_db(np.array([f]))[0]) / 10)
    ff = np.linspace(1, fs / 2, 200000)
    white_gain = float(np.trapezoid(10 ** (a_weight_db(ff) / 10), ff) / (fs / 2))  # mean A-weight power of white noise
    for name, (a, b, sg, tones) in phases.items():
        m = (t >= a) & (t < b)
        x[m] += rng.normal(0, sg, m.sum())
        for fr, amp in tones:
            x[m] += amp * np.sin(2 * np.pi * fr * t[m] + 0.3)
        ms = (sg**2 + sig_bg**2) * white_gain + sum(amp**2 / 2 * w2(fr) for fr, amp in tones)
        truth[name] = (level_db(ms), {fr: level_db(amp**2 / 2 * w2(fr)) for fr, amp in tones})
    cal = 0.05 * np.sin(2 * np.pi * 1000 * np.arange(6 * fs) / fs) + rng.normal(0, 1e-4, 6 * fs)
    tmp = Path(tempfile.mkdtemp(prefix="audio_selftest_"))
    cal_path, syn_path = str(tmp / "cal.wav"), str(tmp / "syn.wav")
    wavfile.write(cal_path, fs, (cal * 32767).astype(np.int16))
    wavfile.write(syn_path, fs, (x * 32767).astype(np.int16))
    # gain: pretend true SPL of calibrator tone is 94 dB -> offset = 94 - 20log10(0.05/sqrt2)
    exp_offset = 94 - level_db(0.05**2 / 2)
    got_offset = calibration_offset(cal_path, 94.0)
    ok = abs(got_offset - exp_offset) < 0.1
    print(f"[cal]    offset expected {exp_offset:.2f}  got {got_offset:.2f}   {'PASS' if ok else 'FAIL'}")
    # A-weight curve spot checks against the IEC table (Z->A: 100 Hz -19.1, 1 kHz 0, 4 kHz +1.0, 8 kHz -1.1)
    spots = {100: -19.1, 1000: 0.0, 4000: 1.0, 8000: -1.1}
    for fr, ref in spots.items():
        v = float(a_weight_db(np.array([fr]))[0])
        o = abs(v - ref) < 0.1
        ok &= o
        print(f"[Aw]     {fr:>5} Hz {v:+.2f} dB (IEC {ref:+.1f})   {'PASS' if o else 'FAIL'}")
    argv = [syn_path, "--auto-onset", "--baseline-s", "1.5", "--lines", "100,200,500", "--harmonics", "1",
            "--cal-wav", cal_path, "--phases", "accel=0:0.25,cruise=0.25:1.75,decel=1.75:2.0"]
    args = build_parser().parse_args(argv)
    args.calibrated = True
    fs2, xs = read_wav(args.wav)
    res = analyse(xs, fs2, args, got_offset)
    print_summary(res)
    d_on = abs(res["motion"]["start_s"] - t0)
    d_off = abs(res["motion"]["end_s"] - 4.0)
    o = d_on < 0.03 and d_off < 0.06
    ok &= o
    print(f"[onset]  start err {d_on * 1e3:.1f} ms, end err {d_off * 1e3:.1f} ms (limit 30/60)   {'PASS' if o else 'FAIL'}")
    for name, (lt, lines_truth) in truth.items():
        got = res["phases"][name]["LAeq"]
        want = lt + got_offset
        o = abs(got - want) < 0.5
        ok &= o
        print(f"[LAeq]   {name:<6} expected {want:.2f} got {got:.2f}   {'PASS' if o else 'FAIL'}")
        for ln in res["phases"][name]["lines"]:
            tl = lines_truth.get(int(ln["freq_hz"]))
            if tl is not None:
                want_l = tl + got_offset
                o = ln["line_dBA"] is not None and abs(ln["line_dBA"] - want_l) < 1.0
                ok &= o
                print(f"[line]   {name:<6} {ln['freq_hz']:>5.0f} Hz expected {want_l:.2f} got {ln['line_dBA']} (prom {ln['prominence_db']} dB)   {'PASS' if o else 'FAIL'}")
            else:  # must not hallucinate a strong line where none was synthesised
                o = ln["prominence_db"] is None or ln["prominence_db"] < 2.0
                ok &= o
                print(f"[null]   {name:<6} {ln['freq_hz']:>5.0f} Hz prominence {ln['prominence_db']} dB (<2 expected)   {'PASS' if o else 'FAIL'}")
    want_delta = truth["accel"][0] - truth["cruise"][0]
    got_delta = res["delta_vs_cruise"]["accel"]["dLAeq_db"]
    o = abs(got_delta - want_delta) < 0.5
    ok &= o
    print(f"[delta]  accel-cruise expected {want_delta:.2f} got {got_delta}   {'PASS' if o else 'FAIL'}")
    print("SELFTEST", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def build_parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("wav", nargs="?")
    p.add_argument("--start", type=float, help="motion start, seconds in the recording")
    p.add_argument("--end", type=float, help="motion end, seconds in the recording")
    p.add_argument("--auto-onset", action="store_true", help="detect start/end from the A-weighted envelope")
    p.add_argument("--baseline-s", type=float, default=1.0, help="leading seconds used as the noise baseline for --auto-onset")
    p.add_argument("--onset-db", type=float, default=6.0, help="envelope must exceed baseline by this many dB")
    p.add_argument("--guard-s", type=float, default=0.01, help="trim this much from both edges of every phase")
    p.add_argument("--bg-s", type=float, default=1.0, help="max length of pre/post background windows")
    p.add_argument("--phases", help="name=a:b,... seconds relative to motion start, e.g. accel=0:0.12,cruise=0.12:0.40")
    p.add_argument("--lines", type=lambda s: [float(v) for v in s.split(",")], default=[100.0, 200.0, 500.0],
                   help="fundamental line frequencies in Hz (F5 frame rates)")
    p.add_argument("--harmonics", type=int, default=3, help="harmonics per fundamental (1 = fundamentals only)")
    p.add_argument("--line-bw", type=float, default=3.0, help="half-width of the line integration band, Hz (>=2.5 bins)")
    p.add_argument("--shaft-rpm", type=float, help="motor shaft rpm during cruise, for order lines")
    p.add_argument("--orders", type=lambda s: [float(v) for v in s.split(",")], help="shaft orders, e.g. 1,2,50,100,200")
    p.add_argument("--cal-wav", help="recording of a 1 kHz calibrator at the same gain")
    p.add_argument("--cal-spl", type=float, default=94.0)
    p.add_argument("--cal-offset-db", type=float, help="dB added to dBFS to obtain SPL (overrides --cal-wav)")
    p.add_argument("--channel", type=int, default=0)
    p.add_argument("--json", help="write full result JSON here")
    p.add_argument("--png", help="write spectrogram PNG (needs matplotlib)")
    p.add_argument("--selftest", action="store_true")
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if args.selftest:
        return selftest()
    if not args.wav:
        print("wav file required (or --selftest)", file=sys.stderr)
        return 2
    if not args.auto_onset and (args.start is None or args.end is None):
        print("give --start and --end, or --auto-onset", file=sys.stderr)
        return 2
    offset = 0.0
    args.calibrated = False
    if args.cal_offset_db is not None:
        offset, args.calibrated = args.cal_offset_db, True
    elif args.cal_wav:
        offset, args.calibrated = calibration_offset(args.cal_wav, args.cal_spl), True
    fs, x = read_wav(args.wav, args.channel)
    res = analyse(x, fs, args, offset)
    res["calibration_offset_db"] = round(offset, 3)
    print_summary(res)
    if args.json:
        with open(args.json, "w") as fh:
            json.dump(res, fh, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
