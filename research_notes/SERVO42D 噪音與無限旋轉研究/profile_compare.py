"""Rest-to-rest motion-law comparison for a fixed distance d and duration T.

Run:  uv run --with numpy python profile_compare.py            (table + checks)
      uv run --with numpy python profile_compare.py --shaped   (input-shaper cost)

Every profile is built as a normalized law s(x), x = t/T in [0, 1], s(0)=0,
s(1)=1, with zero velocity at both ends.  Physical quantities follow by pure
scaling:  q = d*s,  v = (d/T)*s',  a = (d/T^2)*s'',  j = (d/T^3)*s''',
integral(a^2) dt = (d^2/T^3) * integral(s''^2) dx.   So the dimensionless
coefficients (Cv, Ca, Cj, Ce) are independent of d and T; the table at the end
just multiplies them out for d=180 deg, T=0.5 s.

Residual vibration: for a load modelled as an undamped mass-spring following
the commanded position y(t) (z'' = w^2 (y - z)), the post-move oscillation
amplitude about the target is |V(jw)| = |integral v(t) exp(-jwt) dt| (the
Fourier transform of the commanded velocity).  We report R(f) = |V|/d.
"""

from __future__ import annotations

import sys

import numpy as np

D_DEG = 180.0
T_SEC = 0.5
N = 200_001  # samples of x in [0,1] for the dimensionless laws (fine, for peaks)
x = np.linspace(0.0, 1.0, N)
dx = x[1] - x[0]


def trapz(y, xs):
    return np.sum((y[1:] + y[:-1]) * 0.5 * np.diff(xs))


# ---------------------------------------------------------------- acceleration-defined laws
def from_accel(acc):
    """Integrate a dimensionless accel array twice (cumulative trapezoid)."""
    v = np.concatenate([[0.0], np.cumsum((acc[1:] + acc[:-1]) * 0.5 * dx)])
    s = np.concatenate([[0.0], np.cumsum((v[1:] + v[:-1]) * 0.5 * dx)])
    return s, v


def normalize_accel(acc):
    s, v = from_accel(acc)
    k = 1.0 / s[-1]
    return acc * k


def piecewise_accel(breaks_and_funcs):
    acc = np.zeros_like(x)
    for lo, hi, f in breaks_and_funcs:
        m = (x >= lo) & (x <= hi)
        acc[m] = f(x[m])
    return acc


def modified_sine_accel():
    # 1/8 quarter-wave(period 1/2), 3/4 of cos wave with period 3/2, 1/8 quarter-wave
    f1 = lambda u: np.sin(4 * np.pi * u)
    f2 = lambda u: np.cos(2 * np.pi * (u - 1 / 8) / 1.5)
    f3 = lambda u: np.sin(4 * np.pi * (u - 1.0))  # = -sin(4 pi (1-u))
    return piecewise_accel([(0, 1 / 8, f1), (1 / 8, 7 / 8, f2), (7 / 8, 1, f3)])


def modified_trap_accel():
    f1 = lambda u: np.sin(4 * np.pi * u)
    f2 = lambda u: np.ones_like(u)
    f3 = lambda u: np.cos(4 * np.pi * (u - 3 / 8))
    f4 = lambda u: -np.ones_like(u)
    f5 = lambda u: -np.cos(4 * np.pi * (u - 7 / 8))
    return piecewise_accel(
        [(0, 1 / 8, f1), (1 / 8, 3 / 8, f2), (3 / 8, 5 / 8, f3), (5 / 8, 7 / 8, f4), (7 / 8, 1, f5)]
    )


def trapezoid_vel_accel(tr):
    """Trapezoidal velocity, accel/decel fraction tr each (tr=0.5 -> triangular)."""
    vmax = 1.0 / (1.0 - tr)
    a = vmax / tr
    return piecewise_accel(
        [(0, tr, lambda u: a + 0 * u), (tr, 1 - tr, lambda u: 0 * u), (1 - tr, 1, lambda u: -a + 0 * u)]
    )


def scurve_accel(tj):
    """Symmetric jerk-limited S-curve, no cruise.  tj = jerk-phase duration / T.
    Accel ramps 0->A in tj, holds, ramps down in tj (accel half = 0.5 T); mirrored for decel.
    tj=0.25 -> triangular accel (bang-bang jerk); tj->0 -> triangular velocity."""
    half = 0.5
    ta = half - 2 * tj
    assert ta >= -1e-12

    def half_wave(u):  # trapezoidal accel pulse of unit height on [0, half]
        out = np.ones_like(u)
        out = np.where(u < tj, u / tj, out)
        out = np.where(u > half - tj, (half - u) / tj, out)
        return out

    acc = np.where(x <= half, half_wave(x), -half_wave(x - half))
    return normalize_accel(acc)


# ---------------------------------------------------------------- polynomial laws
def poly_law(coeffs):
    """coeffs[k] is the coefficient of x^k."""
    c = np.array(coeffs, float)
    s = np.polyval(c[::-1], x)
    d1 = np.polyder(c[::-1], 1)
    d2 = np.polyder(c[::-1], 2)
    return s, np.polyval(d1, x), np.polyval(d2, x)


def build_profiles():
    P = {}

    def add(name, a, v=None, s=None):
        if v is None or s is None:
            s, v = from_accel(a)
        P[name] = dict(a=a, v=v, s=s)

    add("trapezoid 1/3-1/3-1/3", trapezoid_vel_accel(1 / 3))
    add("triangular vel (bang-bang a)", trapezoid_vel_accel(0.5))
    add("S-curve tj=T/8 (ta=T/4)", scurve_accel(1 / 8))
    add("S-curve tj=T/4 (no a-plateau)", scurve_accel(0.25))
    s, v, a = poly_law([0, 0, 3, -2])
    add("cubic", a, v, s)
    s, v, a = poly_law([0, 0, 0, 10, -15, 6])
    add("quintic (3-4-5, min-jerk)", a, v, s)
    s, v, a = poly_law([0, 0, 0, 0, 35, -84, 70, -20])
    add("7th-order (4-5-6-7, project)", a, v, s)
    add("cycloidal", 2 * np.pi * np.sin(2 * np.pi * x))
    add("modified sine", normalize_accel(modified_sine_accel()))
    add("modified trapezoid", normalize_accel(modified_trap_accel()))
    return P


def jerk_of(a):
    return np.gradient(a, dx)


def stats(p):
    a, v = p["a"], p["v"]
    # jerk: finite difference peaks near step discontinuities are numerically unbounded.
    # Report the max over the interior, away from 1e-3 of discontinuities, plus analytic note.
    j = jerk_of(a)
    # an acceleration STEP (|da| per sample >> smooth-profile level) means impulsive (infinite) jerk
    a_step = np.max(np.abs(np.diff(a)))
    steps = a_step > 0.02
    m = (x > 2e-5) & (x < 1 - 2e-5)
    jpk = np.inf if steps else np.max(np.abs(j[m]))
    j0 = j[3]
    return dict(
        Cv=np.max(np.abs(v)),
        Ca=np.max(np.abs(a)),
        Cj=jpk,
        j0=j0,
        j_mid=j[N // 2],
        a0=a[0],
        v_end=v[-1],
        s_end=p["s"][-1],
        Ce=trapz(a * a, x),  # integral a^2 dx (dimensionless)
        Cj2=np.inf if steps else trapz(j[m] ** 2, x[m]),
        a_step=a_step if steps else 0.0,
    )


# ---------------------------------------------------------------- spectra
FS = 20_000.0  # Hz for spectra
def physical_signals(p):
    t = np.arange(0, T_SEC, 1 / FS)
    xi = t / T_SEC
    a = np.interp(xi, x, p["a"]) * D_DEG / T_SEC**2
    v = np.interp(xi, x, p["v"]) * D_DEG / T_SEC
    return t, a, v


def spectrum_bands(p, bands=((0, 10), (10, 100), (100, 1000))):
    """Energy fraction of (periodic-extended zero-padded) acceleration in bands."""
    t, a, v = physical_signals(p)
    nfft = 1 << 18
    A = np.fft.rfft(a, nfft) / FS
    f = np.fft.rfftfreq(nfft, 1 / FS)
    e = np.abs(A) ** 2
    tot = e.sum()
    return {b: e[(f >= b[0]) & (f < b[1])].sum() / tot for b in bands}


def residual_R(p, freqs):
    """R(f) = |V(j 2 pi f)| / d, V = Fourier transform of commanded velocity."""
    t, a, v = physical_signals(p)
    out = []
    dt = 1 / FS
    for fr in freqs:
        w = 2 * np.pi * fr
        z = np.sum(v * np.exp(-1j * w * t)) * dt
        out.append(abs(z) / D_DEG)
    return np.array(out)


def env_R(p, f, half=0.05, n=60):
    """Envelope (max over +-5 % window) of R: avoids reading exact spectral nulls."""
    return residual_R(p, np.linspace(f * (1 - half), f * (1 + half), n)).max()


def tracking_peak(p, f_bw, zeta=0.7, vel_ff=False):
    """Peak |y - z| [deg] of a 2nd-order servo (w=2 pi f_bw) following the law.
    e'' + 2 zeta w e' + w^2 e = a + (0 if vel_ff else 2 zeta w v)   (derived from z''+2zw z'+w^2 z = w^2 y)."""
    t, a, v = physical_signals(p)
    w = 2 * np.pi * f_bw
    dt = 1 / FS
    e = ed = 0.0
    pk = 0.0
    for ai, vi in zip(a, v):
        f = ai + (0.0 if vel_ff else 2 * zeta * w * vi)
        edd = f - 2 * zeta * w * ed - w * w * e
        ed += edd * dt
        e += ed * dt
        pk = max(pk, abs(e))
    return pk


def band_peak(p, lo, hi, n=900):
    f = np.linspace(lo, hi, n)
    R = residual_R(p, f)
    return R.max(), f[R.argmax()]


# ---------------------------------------------------------------- input shapers
def zv(f, zeta=0.0):
    wd = 2 * np.pi * f * np.sqrt(1 - zeta**2)
    K = np.exp(-zeta * np.pi / np.sqrt(1 - zeta**2))
    A = np.array([1.0, K]) / (1 + K)
    return A, np.array([0.0, np.pi / wd])


def zvd(f, zeta=0.0):
    wd = 2 * np.pi * f * np.sqrt(1 - zeta**2)
    K = np.exp(-zeta * np.pi / np.sqrt(1 - zeta**2))
    A = np.array([1.0, 2 * K, K * K]) / (1 + 2 * K + K * K)
    return A, np.array([0.0, np.pi / wd, 2 * np.pi / wd])


def shaped_R(p_v_fn, T_base, shaper, freqs, half=0.05, n=40):
    """Envelope of residual |V|/d: base law (duration T_base) convolved with shaper impulses."""
    A, tau = shaper
    tb = np.arange(0, T_base, 1 / FS)
    vb = np.interp(tb / T_base, x, p_v_fn) * D_DEG / T_base
    out = []
    for fc in freqs:
        best = 0.0
        for fr in np.linspace(fc * (1 - half), fc * (1 + half), n):
            w = 2 * np.pi * fr
            Vb = np.sum(vb * np.exp(-1j * w * tb)) / FS
            S = np.sum(A * np.exp(-1j * w * tau))
            best = max(best, abs(Vb * S) / D_DEG)
        out.append(best)
    return np.array(out)


def main():
    P = build_profiles()
    S = {k: stats(p) for k, p in P.items()}

    print("== dimensionless coefficients (per unit d, T) ==")
    print(f"{'profile':36s} {'Cv':>6s} {'Ca':>6s} {'Cj':>7s} {'int a^2':>8s} {'a(0)':>6s} {'j(0+)':>7s} {'j(mid)':>7s}  v_end s_end")
    for k, s in S.items():
        print(f"{k:36s} {s['Cv']:6.3f} {s['Ca']:6.3f} {s['Cj']:7.2f} {s['Ce']:8.2f} {s['a0']:6.2f} {s['j0']:7.1f} {s['j_mid']:7.1f}  {s['v_end']:+.1e} {s['s_end']:.4f}")

    print("\n== physical, d=%.0f deg T=%.2f s ==" % (D_DEG, T_SEC))
    k1, k2, k3 = D_DEG / T_SEC, D_DEG / T_SEC**2, D_DEG / T_SEC**3
    print(f"{'profile':36s} {'vpk deg/s':>9s} {'apk deg/s2':>11s} {'jpk deg/s3':>11s} {'int a^2 (rel cubic)':>20s}")
    ref = S["cubic"]["Ce"]
    for k, s in S.items():
        jt = "inf (a-step)" if np.isinf(s['Cj']) else f"{s['Cj']*k3:.0f}"
        print(f"{k:36s} {s['Cv']*k1:9.0f} {s['Ca']*k2:11.0f} {jt:>11s} {s['Ce']/ref:20.3f}")

    print("\n== acceleration-spectrum energy fraction by band (T=0.5 s) ==")
    for k, p in P.items():
        b = spectrum_bands(p)
        Ce = S[k]["Ce"]
        print(f"{k:36s} <10Hz {b[(0,10)]*100:6.2f}%  10-100Hz {b[(10,100)]*100:7.4f}%  >100Hz {b[(100,1000)]*100:9.5f}%"
              f"   abs 10-100Hz [int a^2 dx units] {b[(10,100)]*Ce:8.4f}  >100Hz {b[(100,1000)]*Ce:10.6f}")

    print("\n== residual vibration envelope R(f)=max|V|/d over +-5% (undamped follower); x d=180 deg -> deg ==")
    fl = (10, 15, 20, 30, 50, 100)
    print(f"{'profile':36s} " + " ".join(f"{f:>8d}Hz" for f in fl))
    for k, p in P.items():
        print(f"{k:36s} " + " ".join(f"{env_R(p, f):10.1e}" for f in fl))

    print("\n== tracking error peak [deg], 2nd-order servo zeta=0.7 ==")
    fb = (5, 10, 20)
    print(f"{'profile':36s} " + " ".join(f"noFF@{f:>2d}Hz" for f in fb) + "   " + " ".join(f"velFF@{f:>2d}Hz" for f in fb))
    for k, p in P.items():
        a1 = [tracking_peak(p, f) for f in fb]
        a2 = [tracking_peak(p, f, vel_ff=True) for f in fb]
        print(f"{k:36s} " + " ".join(f"{v:9.2f}" for v in a1) + "   " + " ".join(f"{v:10.3f}" for v in a2))

    print("\n== profile's own velocity content in 10-40 Hz (RMS of band-passed v / peak v), via zero-padded FFT ==")
    for k, p in P.items():
        t, a_, v_ = physical_signals(p)
        nfft = 1 << 18
        Vf = np.fft.rfft(v_, nfft)
        f = np.fft.rfftfreq(nfft, 1 / FS)
        Vf[(f < 10) | (f > 40)] = 0
        vb = np.fft.irfft(Vf, nfft)[: len(v_)]
        print(f"{k:36s} {np.sqrt(np.mean(vb**2)) / np.max(np.abs(v_)) * 100:7.3f} % of peak v (RMS over the 0.5 s move)")

    # Minimum int a^2 check (numerical optimum over a family): cubic is the EL solution.
    print("\nChecks: cubic Ce=12 ->", S["cubic"]["Ce"], "; quintic int j^2=", S["quintic (3-4-5, min-jerk)"]["Cj2"], "(analytic 720)")
    print("analytic: quintic Ca=10/sqrt3 =", 10 / np.sqrt(3), "; cycloid Ca=2pi =", 2 * np.pi, "Cj=4pi^2 =", 4 * np.pi**2)

    # trapezoid family: Ca = 1/(tr(1-tr))
    print("\ntrapezoid-velocity family Ca=1/(tr(1-tr)):")
    for tr in (0.5, 0.4, 1 / 3, 0.25, 0.2, 0.1):
        print(f"  tr={tr:.3f}  Ca={1/(tr*(1-tr)):.3f}  Cv={1/(1-tr):.3f}")

    print("\nS-curve family (no cruise): Ca = 4/(1-2tj), Cj = Ca/tj")
    for tj in (1 / 16, 1 / 8, 1 / 6, 0.2, 0.25):
        Ca = 4 / (1 - 2 * tj)
        print(f"  tj={tj:.4f}  Ca={Ca:.3f}  Cj={Ca/tj:.1f}  Cv={Ca*(0.5-tj):.3f}")

    if "--shaped" in sys.argv:
        shaped_cost()


def shaped_cost():
    """Total time held at T=0.5 s: base law is compressed to T-shaper_len."""
    P = build_profiles()
    base_names = ["quintic (3-4-5, min-jerk)", "7th-order (4-5-6-7, project)", "cycloidal"]
    print("\n== input shaping at fixed total T=0.5 s: base law duration = T - shaper length ==")
    for fn in (20.0, 40.0, 80.0):
        for sname, sh in (("ZV", zv(fn)), ("ZVD", zvd(fn))):
            Lsh = sh[1][-1]
            Tb = T_SEC - Lsh
            for bn in base_names:
                p = P[bn]
                Ca = stats(p)["Ca"] * D_DEG / Tb**2
                f_test = np.array([0.7 * fn, 0.85 * fn, fn, 1.15 * fn, 1.3 * fn])
                R = shaped_R(p["v"], Tb, sh, f_test)
                R0 = np.array([env_R(p, ff) for ff in f_test])
                print(
                    f"fn={fn:4.0f}Hz {sname:3s} Lsh={Lsh*1e3:5.1f}ms {bn:30s} apk={Ca:7.0f} "
                    + " ".join(f"{r:8.1e}" for r in R)
                    + " | unshaped: "
                    + " ".join(f"{r:8.1e}" for r in R0)
                )


if __name__ == "__main__":
    main()
