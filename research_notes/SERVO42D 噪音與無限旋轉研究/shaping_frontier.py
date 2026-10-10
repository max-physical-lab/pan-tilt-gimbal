"""Speed-vs-residual-vibration frontier for a rest-to-rest move under accel/jerk/speed caps.

Run:  uv run --with numpy --with scipy python shaping_frontier.py [quick]

Plant model (same as profile_compare.py): undamped mass-spring load following the commanded
position, residual amplitude after the move = |V(j w)|, V = Fourier transform of the commanded
velocity (units: degrees of payload swing for a given move distance d).  Damping would only help.

Families compared at equal total move time T and, where stated, equal physical caps:
  7th / quintic / cycloidal  : closed-form laws (7th = project's current law)
  shaped(base, shaper)       : base law compressed to T - shaper_len, convolved with ZV/ZVD/EI
                               (total duration stays T, as a post-planner stage would do)
  LP-opt                     : piecewise-constant-jerk trajectory minimising the worst residual in the band
                               subject to |a|<=A, |jerk|<=J, |v|<=V, rest-to-rest, duration T
                               (a linear program; an upper bound on what ANY command shaper can do
                               for this model and these caps)
"""

from __future__ import annotations

import functools
import math
import sys

import numpy as np
from scipy.optimize import linprog

from shaping_shapers import SHAPERS, normalised

D = 180.0  # Tilt platform degrees; everything scales linearly with d (residual/d is d-free)
# Caps = the project's own 7th-order law at T_ref=0.5 s on Tilt (profile_compare.py): peak a=5409 deg/s^2,
# peak jerk 75,600 deg/s^3 at the a-zero-crossing, peak v 788 deg/s.  V_CAP is the software ceiling (960).
A_CAP, J_CAP, V_CAP = 5409.0, 75600.0, 960.0
FS = 20000.0
print = functools.partial(print, flush=True)  # noqa: A001


# ------------------------------------------------------------------ closed-form laws on a fine grid
def law_signals(name, T, fs=FS):
    t = np.arange(0, T, 1 / fs)
    x = t / T
    if name == "7th":
        sp = 140 * x**3 * (1 - x) ** 3
    elif name == "quintic":
        sp = 30 * x**2 * (1 - x) ** 2
    elif name == "cycloidal":
        sp = 1 - np.cos(2 * np.pi * x)
    else:
        raise ValueError(name)
    v = sp * D / T
    return t, v


def peaks_from_v(v, fs=FS):
    a = np.gradient(v, 1 / fs)
    j = np.gradient(a, 1 / fs)
    m = slice(3, -3)
    return float(np.max(np.abs(v))), float(np.max(np.abs(a[m]))), float(np.max(np.abs(j[m])))


def residual(v, freqs, fs=FS):
    t = np.arange(len(v)) / fs
    out = []
    for f in freqs:
        w = 2 * math.pi * f
        out.append(abs(np.sum(v * np.exp(-1j * w * t)) / fs))
    return np.array(out)


def band(fr, delta, n=15):
    return np.linspace(fr * (1 - delta), fr * (1 + delta), n) if delta > 0 else np.array([fr])


def lp_band(fr, delta, spacing_hz=0.4):
    """LP frequency samples: |V(f)| varies on a ~1/T (=2 Hz) scale, so sample every ~0.4 Hz."""
    if delta <= 0:
        return np.array([fr])
    n = max(7, int(math.ceil(2 * delta * fr / spacing_hz)) + 1)
    return band(fr, delta, n)


def shaped_v(base, T, shaper_name, fr):
    A, Ts = normalised(SHAPERS[shaper_name](fr, 0.0))
    Tn = Ts[-1]
    Tb = T - Tn
    if Tb <= 0.05:
        return None
    tb, vb = law_signals(base, Tb)
    n = int(round(T * FS))
    v = np.zeros(n)
    for a_i, t_i in zip(A, Ts):
        k = int(round(t_i * FS))
        m = min(len(vb), n - k)
        v[k : k + m] += a_i * vb[:m]
    return v


# ------------------------------------------------------------------ LP (piecewise-constant jerk)
def lp_trajectory(T, fr_band, A=A_CAP, J=J_CAP, V=V_CAP, dt_target=0.0025, ndir=16, objective="minmax", eps=None):
    """Min worst-case residual over fr_band for duration T.  Returns (v_fine, status, r_lp)."""
    N = max(40, int(round(T / dt_target)))
    dt = T / N
    # state propagation matrices: S_k = sum_i Phi^(k-1-i) B u_i, S=(p,v,a)
    Phi = np.array([[1, dt, dt * dt / 2], [0, 1, dt], [0, 0, 1.0]])
    B = np.array([dt**3 / 6, dt**2 / 2, dt])
    Pk = np.zeros((N + 1, 3, N))
    # Pk[k][:, i] = Phi^(k-1-i) B for i<k
    powers = [np.eye(3)]
    for _ in range(N):
        powers.append(powers[-1] @ Phi)
    for k in range(1, N + 1):
        for i in range(k):
            Pk[k, :, i] = powers[k - 1 - i] @ B
    # also need states at step starts for v(tau) sampling: use Pk[i] (state at start of step i)
    P, Vn, An = Pk[:, 0, :], Pk[:, 1, :], Pk[:, 2, :]
    # Gauss-Legendre quadrature within each step for Fourier integral of v
    gx, gw = np.polynomial.legendre.leggauss(4)
    tau = (gx + 1) * dt / 2
    wq = gw * dt / 2
    nf = len(fr_band)
    Gre = np.zeros((nf, N))
    Gim = np.zeros((nf, N))
    for fi, f in enumerate(fr_band):
        w = 2 * math.pi * f
        for i in range(N):
            # v(t_i + tau) = v_i + a_i*tau + u_i*tau^2/2 ; v_i,a_i linear in u (rows of Vn[i], An[i])
            rowv = Vn[i][None, :] + np.outer(tau, An[i]) + 0.0
            rowv = rowv.copy()
            rowv[:, i] += tau * tau / 2
            ph = np.exp(-1j * w * (i * dt + tau))
            contrib = (wq * ph)[:, None] * rowv  # (4, N)
            s = contrib.sum(axis=0)
            Gre[fi] += s.real
            Gim[fi] += s.imag
    # variables x = [u (N), r]   (minjerk: r is the peak-jerk variable, residual fixed <= eps)
    nvar = N + 1
    minjerk = objective == "minjerk"
    c = np.zeros(nvar)
    A_ub = []
    b_ub = []
    dirs = np.linspace(0, math.pi, ndir, endpoint=False)  # |z|<=r via +/- projections
    for fi in range(nf):
        for th in dirs:
            row = np.zeros(nvar)
            row[:N] = math.cos(th) * Gre[fi] + math.sin(th) * Gim[fi]
            if minjerk:
                A_ub.append(row); b_ub.append(eps)
                row2 = row.copy(); row2[:N] *= -1
                A_ub.append(row2); b_ub.append(eps)
            else:
                row[N] = -1.0
                A_ub.append(row); b_ub.append(0.0)
                row2 = row.copy(); row2[:N] *= -1
                A_ub.append(row2); b_ub.append(0.0)
    for k in range(1, N):
        for sgn in (1, -1):
            row = np.zeros(nvar); row[:N] = sgn * An[k]; A_ub.append(row); b_ub.append(A)
            row = np.zeros(nvar); row[:N] = sgn * Vn[k]; A_ub.append(row); b_ub.append(V)
    A_eq = [np.r_[P[N], 0.0], np.r_[Vn[N], 0.0], np.r_[An[N], 0.0]]
    b_eq = [D, 0.0, 0.0]
    bounds = [(-J, J)] * N + [(0, None)]
    c[N] = 1.0
    if minjerk:
        for i in range(N):
            r1 = np.zeros(nvar); r1[i] = 1.0; r1[N] = -1.0; A_ub.append(r1); b_ub.append(0.0)
            r2 = np.zeros(nvar); r2[i] = -1.0; r2[N] = -1.0; A_ub.append(r2); b_ub.append(0.0)
    res = linprog(c, A_ub=np.array(A_ub), b_ub=np.array(b_ub), A_eq=np.array(A_eq), b_eq=np.array(b_eq),
                  bounds=bounds, method="highs", options={"time_limit": 30.0})
    if res.status != 0:
        return None, res.status, None
    u = res.x[:N]
    # fine reconstruction of v on the 20 kHz grid (exact piecewise quadratic)
    v_nodes = Vn @ u
    a_nodes = An @ u
    tt = np.arange(0, T, 1 / FS)
    idx = np.minimum((tt / dt).astype(int), N - 1)
    s = tt - idx * dt
    v = v_nodes[idx] + a_nodes[idx] * s + u[idx] * s * s / 2
    return v, 0, res.x[N]


def feasible_min_T(A, J, V):
    lo, hi = 0.15, 1.5
    for _ in range(22):
        mid = (lo + hi) / 2
        v, st, _ = lp_trajectory(mid, np.array([20.0]), A, J, V, dt_target=0.005)
        if st == 0:
            hi = mid
        else:
            lo = mid
    return hi


# ------------------------------------------------------------------ driver
def tmin_table(fr, delta, jcap, eps_list, Ts):
    """For each family: smallest T on the grid with caps respected and worst-band residual <= eps."""
    fb_lp = lp_band(fr, delta)
    fb_eval = band(fr, delta, 31)
    fam = {}
    for name in ("7th", "quintic", "cycloidal"):
        r, ok = [], []
        for T in Ts:
            _, v = law_signals(name, T)
            vp, ap, jp = peaks_from_v(v)
            ok.append(ap <= A_CAP * 1.001 and jp <= jcap * 1.001 and vp <= V_CAP)
            r.append(residual(v, fb_eval).max())
        fam[name] = (np.array(r), np.array(ok))
    for sh in ("ZV", "MZV", "ZVD", "EI"):
        for base in ("7th", "cycloidal"):
            r, ok = [], []
            for T in Ts:
                v = shaped_v(base, T, sh, fr)
                if v is None:
                    r.append(np.inf); ok.append(False); continue
                vp, ap, jp = peaks_from_v(v)
                ok.append(ap <= A_CAP * 1.001 and jp <= jcap * 1.001 and vp <= V_CAP)
                r.append(residual(v, fb_eval).max())
            fam[f"{sh}+{base}"] = (np.array(r), np.array(ok))
    r, ok = [], []
    for T in Ts:
        v, st, _ = lp_trajectory(T, fb_lp, J=jcap)
        if st != 0:
            r.append(np.inf); ok.append(False)
        else:
            r.append(residual(v, fb_eval).max()); ok.append(True)
    fam["LP-opt"] = (np.array(r), np.array(ok))
    return fam


def report(fr, delta, jcap, eps_list, Ts):
    fam = tmin_table(fr, delta, jcap, eps_list, Ts)
    print(f"\n=== f_r={fr:g} Hz, band +-{delta*100:.0f}%, jerk cap {jcap:.0f} deg/s^3 (a-cap {A_CAP:.0f}, v-cap {V_CAP:.0f}); T grid {Ts[0]:.2f}-{Ts[-1]:.2f} s ===")
    print(f"{'family':18s} {'res@0.50s[deg]':>14s}  " + "  ".join(f"Tmin(res<={e:g}deg)" for e in eps_list))
    i50 = int(np.argmin(abs(Ts - 0.50)))
    for name, (r, ok) in fam.items():
        cells = []
        for e in eps_list:
            m = ok & (r <= e)
            cells.append(f"{Ts[m][0]:>16.2f}" if m.any() else f"{'  >%.2f' % Ts[-1:][0]:>16s}")
        r50 = f"{r[i50]:.4f}" + ("" if ok[i50] else "*")
        print(f"{name:18s} {r50:>14s}  " + "  ".join(cells))
    return fam


def jerk_pareto(fr, delta, eps, Ts, jcap=1e9):
    """Min achievable peak jerk (and the 10-100 Hz accel energy / int a^2 of that solution) vs T,
    subject to worst-band residual <= eps, |a|<=A_CAP, |v|<=V_CAP.  Compare: 7th & cycloidal at the same T."""
    fb_lp = lp_band(fr, delta)
    fb_eval = band(fr, delta, 31)
    print(f"\n=== peak-jerk Pareto: f_r={fr:g} Hz band +-{delta*100:.0f}% residual<={eps} deg (a<={A_CAP:.0f}, v<={V_CAP:.0f}) ===")
    print(f"{'T[s]':>5s} | {'LP min peak jerk':>16s} {'(res)':>7s} {'int a^2 rel 7th@T':>18s} | {'7th peak jerk':>13s} {'7th res':>8s} {'7th a_pk':>8s} | {'cycl jerk':>9s} {'cycl res':>8s} {'cycl a_pk':>9s}")
    for T in Ts:
        v, st, jpk = lp_trajectory(T, fb_lp, J=jcap, objective="minjerk", eps=eps)
        _, v7 = law_signals("7th", T)
        _, vc = law_signals("cycloidal", T)
        p7 = peaks_from_v(v7); pc = peaks_from_v(vc)
        r7 = residual(v7, fb_eval).max(); rc = residual(vc, fb_eval).max()
        e7 = float(np.sum(np.gradient(v7, 1 / FS) ** 2) / FS)
        if st != 0:
            lp = f"{'infeasible':>16s} {'':>7s} {'':>18s}"
        else:
            rl = residual(v, fb_eval).max()
            el = float(np.sum(np.gradient(v, 1 / FS) ** 2) / FS)
            lp = f"{jpk:16.0f} {rl:7.4f} {el/e7:18.2f}"
        print(f"{T:5.2f} | {lp} | {p7[2]:13.0f} {r7:8.4f} {p7[1]:8.0f} | {pc[2]:9.0f} {rc:8.4f} {pc[1]:9.0f}")


def main():
    quick = "quick" in sys.argv
    print(f"caps (Tilt d={D:g} deg): |a|<={A_CAP:.0f} deg/s^2, |jerk|<={J_CAP:.0f} deg/s^3, |v|<={V_CAP:.0f} deg/s")
    Tmin = feasible_min_T(A_CAP, J_CAP, V_CAP)
    Tmin_nojerk = feasible_min_T(A_CAP, 1e9, V_CAP)
    print(f"minimum feasible duration (no residual constraint): with jerk cap {Tmin:.3f} s ; without jerk cap (bang-bang a) {Tmin_nojerk:.3f} s ; "
          f"closed form 2*sqrt(d/a)={2*math.sqrt(D/A_CAP):.3f} s")
    for name in ("7th", "quintic", "cycloidal"):
        _, v = law_signals(name, 0.5)
        vp, ap, jp = peaks_from_v(v)
        print(f"  law {name:9s} @T=0.5: peak v {vp:6.0f}, a {ap:6.0f}, jerk {jp:8.0f}   -> smallest T respecting a-cap: "
              f"{0.5*math.sqrt(ap/A_CAP):.3f} s, jerk-cap: {0.5*(jp/J_CAP)**(1/3):.3f} s")
    Ts = np.round(np.arange(0.30, 0.801, 0.01), 3) if not quick else np.round(np.arange(0.36, 0.601, 0.02), 3)
    eps = (0.05, 0.02, 0.01)
    cases = [(20.0, 0.15, J_CAP), (20.0, 0.15, 2e5), (12.0, 0.15, J_CAP), (30.0, 0.15, J_CAP),
             (20.0, 0.0, J_CAP), (20.0, 0.30, J_CAP)]
    if quick:
        cases = cases[:1]
    sel = [a for a in sys.argv if a.startswith("case=")]
    if sel:
        cases = [cases[int(i)] for i in sel[0][5:].split(",") if i != ""]
    for fr, delta, jc in cases:
        report(fr, delta, jc, eps, Ts)
    if not quick and (not sel or "jerk" in sys.argv):
        for fr in (12.0, 20.0, 30.0):
            jerk_pareto(fr, 0.15, 0.02, [0.44, 0.46, 0.48, 0.50, 0.55, 0.60, 0.70])


if __name__ == "__main__":
    main()
