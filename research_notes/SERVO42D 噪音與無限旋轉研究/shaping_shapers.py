"""Input-shaper catalogue (Klipper definitions), sensitivity, delay cost, Klipper
'smoothing' max_accel, and equal-residual speed gain vs. an unshaped bang-bang move.

Run:  uv run --with numpy --with scipy python shaping_shapers.py

Shaper pulse definitions are re-implemented from klippy/extras/shaper_defs.py
(Klipper master, fetched 2026-10-09): ZV/ZVD closed form, EI polynomial
expansion in the damping ratio (v_tol=0.05), 2HUMP_EI / 3HUMP_EI expansion
tables, MZV = 3 pulses over 0.75 Td (solved here from the zero-vibration
conditions; verified to give zero residual at the design frequency).
Klipper's 'smoothing' and 'max_accel' use shaper_calibrate.py
_get_shaper_smoothing / find_shaper_max_accel (TARGET_SMOOTHING=0.12 mm,
scv=5 mm/s) which is re-implemented verbatim.
"""

from __future__ import annotations

import math

import numpy as np

DEFAULT_DAMPING = 0.1


# ----------------------------------------------------------------- definitions
def zv(f, z=DEFAULT_DAMPING):
    df = math.sqrt(1 - z * z)
    K = math.exp(-z * math.pi / df)
    td = 1.0 / (f * df)
    return [1.0, K], [0.0, 0.5 * td]


def zvd(f, z=DEFAULT_DAMPING):
    df = math.sqrt(1 - z * z)
    K = math.exp(-z * math.pi / df)
    td = 1.0 / (f * df)
    return [1.0, 2 * K, K * K], [0.0, 0.5 * td, td]


def mzv(f, z=DEFAULT_DAMPING, n=3, t=0.75):
    """Klipper MZV: undamped amplitudes solved from C=S=0 at T_i=i*t/(n-1) Td, then K^i damping."""
    ph = 2 * math.pi * np.arange(n) * t / (n - 1)  # phase in undamped Td units
    M = np.vstack([np.ones(n), np.cos(ph), np.sin(ph)])
    # n=3: unique solution of M A = [1,0,0]
    A = np.linalg.solve(M, np.array([1.0, 0.0, 0.0]))
    T = np.arange(n) * t / (n - 1)
    df = math.sqrt(1 - z * z)
    K = math.exp(-2 * t * z * math.pi / ((n - 1) * df))
    td = 1.0 / (f * df)
    A = [A[i] * K**i for i in range(n)]
    T = [T[i] * td for i in range(n)]
    return A, T


def ei(f, z=DEFAULT_DAMPING, v=0.05):
    df = math.sqrt(1 - z * z)
    td = 1.0 / (f * df)
    dr = z
    a1 = (0.24968 + 0.24961 * v) + ((0.80008 + 1.23328 * v) + (0.49599 + 3.17316 * v) * dr) * dr
    a3 = (0.25149 + 0.21474 * v) + ((-0.83249 + 1.41498 * v) + (0.85181 - 4.90094 * v) * dr) * dr
    a2 = 1 - a1 - a3
    t2 = 0.4999 + (((0.46159 + 8.57843 * v) * v) + (((4.26169 - 108.644 * v) * v) + ((1.75601 + 336.989 * v) * v) * dr) * dr) * dr
    return [a1, a2, a3], [0.0, t2 * td, td]


def _expansion(f, z, t, a):
    tau = 1.0 / f
    T, A = [], []
    k = len(a[0])
    for i in range(len(a)):
        u = t[i][k - 1]
        w = a[i][k - 1]
        for j in range(k - 1):
            u = u * z + t[i][k - j - 2]
            w = w * z + a[i][k - j - 2]
        T.append(u * tau)
        A.append(w)
    return A, T


def hump2(f, z=DEFAULT_DAMPING):
    t = [[0.0, 0.0, 0.0, 0.0], [0.49890, 0.16270, -0.54262, 6.16180],
         [0.99748, 0.18382, -1.58270, 8.17120], [1.49920, -0.09297, -0.28338, 1.85710]]
    a = [[0.16054, 0.76699, 2.26560, -1.22750], [0.33911, 0.45081, -2.58080, 1.73650],
         [0.34089, -0.61533, -0.68765, 0.42261], [0.15997, -0.60246, 1.00280, -0.93145]]
    return _expansion(f, z, t, a)


def hump3(f, z=DEFAULT_DAMPING):
    t = [[0.0, 0.0, 0.0, 0.0], [0.49974, 0.23834, 0.44559, 12.4720],
         [0.99849, 0.29808, -2.36460, 23.3990], [1.49870, 0.10306, -2.01390, 17.0320],
         [1.99960, -0.28231, 0.61536, 5.40450]]
    a = [[0.11275, 0.76632, 3.29160, -1.44380], [0.23698, 0.61164, -2.57850, 4.85220],
         [0.30008, -0.19062, -2.14560, 0.13744], [0.23775, -0.73297, 0.46885, -2.08650],
         [0.11244, -0.45439, 0.96382, -1.46000]]
    return _expansion(f, z, t, a)


SHAPERS = {"ZV": zv, "MZV": mzv, "ZVD": zvd, "EI": ei, "2HUMP_EI": hump2, "3HUMP_EI": hump3}


def normalised(shaper):
    A, T = shaper
    A = np.array(A, float)
    return A / A.sum(), np.array(T, float)


def residual_fraction(shaper, f_true, z_true=DEFAULT_DAMPING):
    """Klipper _estimate_shaper: residual vibration relative to one unit impulse."""
    A, T = normalised(shaper)
    w = 2 * math.pi * np.asarray(f_true, float)
    damp = z_true * w
    wd = w * math.sqrt(1 - z_true**2)
    W = A * np.exp(np.outer(-damp, (T[-1] - T)))
    S = (W * np.sin(np.outer(wd, T))).sum(axis=1)
    C = (W * np.cos(np.outer(wd, T))).sum(axis=1)
    return np.sqrt(S**2 + C**2)


def smoothing(shaper, accel=5000.0, scv=5.0):
    """Klipper _get_shaper_smoothing, verbatim logic."""
    half = accel * 0.5
    A, T = shaper
    inv_D = 1.0 / sum(A)
    ts = sum(A[i] * T[i] for i in range(len(T))) * inv_D
    o90 = o180 = 0.0
    for i in range(len(T)):
        if T[i] >= ts:
            o90 += A[i] * (scv + half * (T[i] - ts)) * (T[i] - ts)
        o180 += A[i] * half * (T[i] - ts) ** 2
    return max(o90 * inv_D * math.sqrt(2.0), o180 * inv_D)


def bisect(func):
    left = right = 1.0
    if not func(1e-9):
        return 0.0
    while not func(left):
        right = left
        left *= 0.5
    if right == left:
        while func(right):
            right *= 2.0
    while right - left > 1e-8:
        mid = (left + right) * 0.5
        if func(mid):
            left = mid
        else:
            right = mid
    return left


def klipper_max_accel(shaper, scv=5.0, target=0.12):
    return bisect(lambda a: smoothing(shaper, a, scv) <= target)


def insensitivity(shaper, level, z_true, f0=1.0):
    """Contiguous band [lo, hi]/f0 around f0 with residual <= level."""
    fs = np.linspace(0.2, 2.5, 4601) * f0
    r = residual_fraction(shaper, fs, z_true)
    i0 = int(np.argmin(abs(fs - f0)))
    if r[i0] > level:
        return None
    lo = hi = i0
    while lo > 0 and r[lo - 1] <= level:
        lo -= 1
    while hi < len(fs) - 1 and r[hi + 1] <= level:
        hi += 1
    return fs[lo] / f0 - 1, fs[hi] / f0 - 1


def main():
    f0 = 50.0
    print("== shaper catalogue @ shaper_freq=50 Hz, design zeta=0.1 (Klipper default) ==")
    print(f"{'shaper':9s} {'n':>2s} {'dur[ms]':>8s} {'dur*f':>6s} {'centroid[ms]':>12s} {'sigma_t[ms]':>11s}  amplitudes")
    cat = {}
    for name, fn in SHAPERS.items():
        A, T = normalised(fn(f0))
        ts = float((A * T).sum())
        sig = math.sqrt(float((A * (T - ts) ** 2).sum()))
        cat[name] = (A, T, ts, sig)
        print(f"{name:9s} {len(A):2d} {T[-1]*1e3:8.2f} {T[-1]*f0:6.3f} {ts*1e3:12.2f} {sig*1e3:11.2f}  {np.round(A,4)}")

    print("\n== reproduction of Klipper table (insensitivity of residual<=5% / <=10%; plant zeta 0.075/0.1/0.15) ==")
    print("Klipper doc (5% | 10%): ZV N/A | +-5 ; MZV +-4 | -10..+15 ; ZVD +-15 | +-22 ; EI +-20 | +-25 ; 2HUMP -40..+45 | -45..+50 ; 3HUMP -50..+60 | -55..+65  [% of shaper_freq]")
    for name, fn in SHAPERS.items():
        sh = fn(f0)
        row = []
        for lvl in (0.05, 0.10):
            band = []
            for z in (0.075, 0.1, 0.15):
                b = insensitivity(sh, lvl, z, f0)
                band.append(b)
            if any(b is None for b in band):
                row.append("N/A (some zeta)" if all(b is None for b in band) else "partial")
            else:
                lo = max(b[0] for b in band)
                hi = min(b[1] for b in band)
                row.append(f"{lo*100:+.0f}..{hi*100:+.0f}%")
        print(f"  {name:9s} 5%: {row[0]:>16s}   10%: {row[1]:>16s}")

    print("\n== undamped plant (zeta=0) sensitivity of the same shapers: worst residual fraction over +-delta ==")
    deltas = (0.05, 0.10, 0.20, 0.30, 0.40)
    print(f"{'shaper':9s} " + " ".join(f"{'+-%d%%' % (d*100):>8s}" for d in deltas) + "   (design zeta=0 shaper; V = residual / single impulse)")
    for name, fn in SHAPERS.items():
        sh = fn(f0, 0.0)
        vals = []
        for d in deltas:
            fs = np.linspace(1 - d, 1 + d, 401) * f0
            vals.append(float(residual_fraction(sh, fs, 0.0).max()))
        print(f"{name:9s} " + " ".join(f"{v:8.3f}" for v in vals))

    print("\n== Klipper smoothing / max_accel (TARGET_SMOOTHING=0.12 mm, scv=5 mm/s, design zeta=0.1) ==")
    print("max_accel [mm/s^2] and K = max_accel / f^2 (max_accel scales ~ f^2 because time offsets ~ 1/f):")
    freqs = (25.0, 35.0, 50.0, 70.0)
    print(f"{'shaper':9s} " + " ".join(f"{'f=%g' % f:>9s}" for f in freqs) + "   K=a/f^2  smoothing@5000,f=50")
    for name, fn in SHAPERS.items():
        accs = [klipper_max_accel(fn(f), 5.0) for f in freqs]
        K = accs[2] / 50.0**2
        sm = smoothing(fn(50.0), 5000.0, 5.0)
        print(f"{name:9s} " + " ".join(f"{a:9.0f}" for a in accs) + f"   {K:7.2f}  {sm:8.4f}")
    print("validation vs Klipper Measuring_Resonances.md example output (shaper fitted freq -> smoothing@5000 / suggested max_accel):")
    doc = {"ZV": (34.4, 0.132, 4500), "MZV": (34.6, 0.170, 3500), "EI": (41.4, 0.188, 3200),
           "2HUMP_EI": (51.8, 0.201, 3000), "3HUMP_EI": (61.8, 0.215, 2800)}
    for name, (fr, sm_doc, acc_doc) in doc.items():
        sh = SHAPERS[name](fr)
        print(f"  {name:9s} f={fr:4.1f}: smoothing {smoothing(sh, 5000.0, 5.0):.3f} (doc {sm_doc}) ; max_accel {klipper_max_accel(sh, 5.0):6.0f} (doc {acc_doc}, doc rounds down to 100/500)")
    print("note: EI/2HUMP/3HUMP are equal-ripple designs whose in-band ripple sits at ~5% (varies with zeta), so their 5% bands above are 'partial'/narrow by construction;")
    print("      the 10% bands and the undamped table below are the reliable comparison. EI/2HUMP/3HUMP smoothing differs 2-10% from the doc example (likely older shaper tables).")

    # ------------------------------------------------------------------ equal residual speed gain
    print("\n== speed gained at equal residual: bang-bang accel move (triangular velocity), undamped follower ==")
    print("Unshaped residual envelope of a bang-bang move: 4a/w^2 (4 accel steps, in phase worst case); shaper scales it by max|S|.")
    print("=> allowed accel multiplier at equal residual  G = 1/max|S(band)|;  T_shaped = 2 sqrt(d/(a G)) + T_n  vs  T_plain = 2 sqrt(d/a).")
    print("Gimbal Tilt example: d=180 deg, residual target eps at payload, f_r design = f_r, plant f in band +-delta (zeta_design=0).")
    d = 180.0
    for fr in (10.0, 15.0, 20.0, 30.0):
        for eps in (0.05,):
            w = 2 * math.pi * fr
            a_plain = eps * w * w / 4.0 * (180.0 / math.pi) * (math.pi / 180.0)  # eps [deg] * w^2 / 4 -> deg/s^2
            T_plain = 2 * math.sqrt(d / a_plain)
            print(f"  f_r={fr:4.0f} Hz eps={eps} deg: plain bang-bang needs a<={a_plain:7.1f} deg/s^2 -> T={T_plain:5.2f} s")
            for delta in (0.0, 0.10, 0.20, 0.30):
                out = []
                for name in ("ZV", "MZV", "ZVD", "EI"):
                    sh = SHAPERS[name](fr, 0.0)
                    A, T = normalised(sh)
                    if delta == 0:
                        S = 1e-3  # perfect knowledge: use a floor, residual limited by model error; skip
                        out.append(f"{name}: n/a")
                        continue
                    fs = np.linspace(1 - delta, 1 + delta, 301) * fr
                    S = float(residual_fraction(sh, fs, 0.0).max())
                    G = 1.0 / S
                    a_s = a_plain * G
                    Tn = float(T[-1])
                    Ts = 2 * math.sqrt(d / a_s) + Tn
                    out.append(f"{name}: S={S:.3f} a={a_s:7.0f} T={Ts:4.2f}s")
                if delta:
                    print(f"      +-{int(delta*100):2d}% freq error | " + " | ".join(out))


if __name__ == "__main__":
    main()
