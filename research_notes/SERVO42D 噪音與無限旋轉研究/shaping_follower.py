"""What does the F5 feedforward follower do to the planner curve before the drive sees it?

Run (read-only use of the repo, no bytecode written):
    uv run --no-project --with numpy --with scipy python shaping_follower.py

Uses the repo's own F5FeedforwardFollower and CoordinatedWaypointPlanner (imported from
../../src) so the numbers are the production code path, not a re-implementation.

Model of the drive (taken from docs/gimbal-motion-control-design.md and f5_feedforward.py, NOT
verified on hardware here): each F5 frame (target T_k, integer speed field s_k, acc=0) makes the
drive's internal reference move toward T_k at speed s_k until the next frame, stopping at T_k.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

sys.dont_write_bytecode = True
REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src"))

import numpy as np  # noqa: E402

from gimbalctl.coordinated_planner import CoordinatedWaypointPlanner  # noqa: E402
from gimbalctl.f5_feedforward import F5FeedforwardFollower, stream_lead_seconds  # noqa: E402
from gimbalctl.motion_types import AxisLimits  # noqa: E402

COUNTS_PER_REV = 16384
GEAR = {"pan": 6.0, "tilt": 4.0}
DIST = {"pan": 40.0, "tilt": 180.0}
RATE = 500.0
DT = 1.0 / RATE
T_REF = 0.5


def counts_per_deg(axis):
    return COUNTS_PER_REV * GEAR[axis] / 360.0


def make_planner(axis, duration=T_REF):
    lim = AxisLimits(max_velocity_dps=2000.0, max_acceleration_dps2=1e6, max_jerk_dps3=1e9)
    return CoordinatedWaypointPlanner({1: lim}, {1: 0.0}, [{1: DIST[axis]}], requested_duration_seconds=duration)


def run_repo_follower(planner, axis, lead_s=None, extra=0.4, rate=RATE, subdivision=16):
    """Return t_k, plan position, drive-reference position (deg, platform) at each frame instant."""
    lead = stream_lead_seconds(rate) if lead_s is None else lead_s
    dt = 1.0 / rate
    cpd = counts_per_deg(axis)
    fol = F5FeedforwardFollower()
    D = planner.duration_seconds
    n = int((D + extra) / dt)
    t = np.arange(n) * dt
    plan = np.zeros(n)
    ref = np.zeros(n)
    speed_fields = np.zeros(n)
    for k, tk in enumerate(t):
        p_now = planner.sample(min(tk, D))[1][0]
        p_lead = planner.sample(min(tk + lead, D))[1][0]
        # reference position seen by the drive BEFORE this frame's command: advance model to tk
        fol._advance_model(tk) if fol._position is not None else None  # noqa: SLF001 (read-only inspection)
        ref[k] = (fol.modelled_position_counts if fol.modelled_position_counts is not None else p_now * cpd) / cpd
        cmd = fol.command(now=tk, current_counts=p_now * cpd, lead_counts=p_lead * cpd, lead_seconds=lead,
                          motor_subdivision=subdivision, max_speed_field=3000)
        speed_fields[k] = cmd.speed_field
        plan[k] = p_now
    return t, plan, ref, speed_fields, lead


def band_rms(sig, fs, lo, hi):
    n = len(sig)
    S = np.fft.rfft(sig * np.hanning(n)) / (np.sum(np.hanning(n)) / 2)
    f = np.fft.rfftfreq(n, 1 / fs)
    m = (f >= lo) & (f <= hi)
    return float(np.sqrt(np.sum(np.abs(S[m]) ** 2) / 2))


def sweep_gain_phase(freqs, axis="tilt", amp_deg=4.0, rate=RATE):
    """Drive the repo follower with p(t)=A sin(wt); estimate gain & phase of drive reference vs p(t)."""
    lead = stream_lead_seconds(rate)
    dt = 1.0 / rate
    cpd = counts_per_deg(axis)
    out = []
    for f in freqs:
        fol = F5FeedforwardFollower()
        n = int(3.0 / dt)
        t = np.arange(n) * dt
        w = 2 * math.pi * f
        ref = np.zeros(n)
        for k, tk in enumerate(t):
            p_now = amp_deg * math.sin(w * tk)
            p_lead = amp_deg * math.sin(w * (tk + lead))
            if fol.modelled_position_counts is not None:
                fol._advance_model(tk)  # noqa: SLF001
            ref[k] = (fol.modelled_position_counts if fol.modelled_position_counts is not None else p_now * cpd) / cpd
            fol.command(now=tk, current_counts=p_now * cpd, lead_counts=p_lead * cpd, lead_seconds=lead,
                        motor_subdivision=16, max_speed_field=3000)
        m = t > 1.0
        s = np.sin(w * t[m])
        c = np.cos(w * t[m])
        a = 2 * np.mean(ref[m] * s)
        b = 2 * np.mean(ref[m] * c)
        gain = math.hypot(a, b) / amp_deg
        phase = math.degrees(math.atan2(b, a))  # + = reference leads plan
        out.append((f, gain, phase))
    return out


def variant_b(planner, axis, mode, extra=0.4, rate=RATE, tau_c=0.015):
    """Decoupled feedforward: speed field = exact finite difference of the plan over the next frame
    (mode 'fd', deadbeat) or plan velocity at frame mid + P correction (mode 'vff'); target = fence
    far ahead (never binding).  Integer rpm quantization kept; model integrates the quantized speed.
    Returns t, plan pos, drive-ref pos (frame starts), and ref velocity (piecewise-constant)."""
    dt = 1.0 / rate
    D = planner.duration_seconds
    n = int((D + extra) / dt)
    t = np.arange(n) * dt
    # motor rpm = platform deg/s * gear / 6  (deg/s * gear /360 *60)
    k_rpm = GEAR[axis] / 6.0
    x = 0.0
    xs = np.zeros(n)
    v_ref = np.zeros(n)
    plan = np.zeros(n)
    for k, tk in enumerate(t):
        xs[k] = x
        p0 = planner.sample(min(tk, D))[1][0]
        p1 = planner.sample(min(tk + dt, D))[1][0]
        plan[k] = p0
        if mode == "fd":
            v = (p1 - x) / dt
        else:
            vm = planner.sample(min(tk + dt / 2, D))[1][1]
            v = vm + (p0 - x) / tau_c
        rpm = v * k_rpm
        rpm_q = round(abs(rpm)) * math.copysign(1.0, rpm) if abs(rpm) >= 0.5 else 0.0
        v_q = rpm_q / k_rpm
        v_ref[k] = v_q
        x += v_q * dt
    return t, plan, xs, v_ref


def main():
    print("== 1. production follower on the 7th-order plan, T_ref=0.5 s, 500 Hz, 16 subdivision ==")
    for axis in ("pan", "tilt"):
        pl = make_planner(axis)
        t, plan, ref, sf, lead = run_repo_follower(pl, axis)
        err = ref - plan
        vplan = np.array([pl.sample(min(tk, pl.duration_seconds))[1][1] for tk in t])
        i = int(np.argmax(np.abs(err)))
        print(f"{axis}: lead={lead*1e3:.0f} ms  max|ref-plan|={np.max(np.abs(err)):.3f} deg at t={t[i]*1e3:.0f} ms  "
              f"(analytic a*L^2/2 at peak accel = {abs(max(np.abs([pl.sample(x)[1][2] for x in np.linspace(0,0.5,501)])))*lead**2/2:.3f} deg)")
        # end-of-move settling of drive reference
        after = np.abs(ref - DIST[axis])
        for thr in (0.1, 0.02, 0.005):
            idx = np.where(after[t >= pl.duration_seconds] < thr)[0]
            ts = (idx[0] * DT) if len(idx) else float("nan")
            print(f"     drive reference within {thr} deg of target {ts*1e3:6.1f} ms after plan end (plan itself already there)")
        print(f"     peak speed field {sf.max():.0f} (=rpm at 16 subdivision); plan peak {max(abs(vplan))*GEAR[axis]/6:.0f} rpm")

    print("\n== 2. swept-sine through the production follower: gain & phase of drive reference vs plan (Tilt, A=4 deg) ==")
    L = stream_lead_seconds(RATE)
    print(f"model e^{{sL}}/(1+sL), L={L*1e3:.0f} ms: corner 1/(2 pi L) = {1/(2*math.pi*L):.2f} Hz")
    print(f"{'f[Hz]':>6s} {'gain meas':>10s} {'gain model':>11s} {'phase meas[deg]':>16s} {'phase model[deg]':>17s}")
    for f, g, ph in sweep_gain_phase([1, 2, 3, 5, 8, 10, 15, 20, 30, 40, 60]):
        wL = 2 * math.pi * f * L
        gm = 1 / math.sqrt(1 + wL * wL)
        phm = math.degrees(wL - math.atan(wL))
        print(f"{f:6.1f} {g:10.4f} {gm:11.4f} {ph:16.1f} {phm:17.1f}")

    print("\n== 3. drive-reference velocity vs plan velocity: 10-100 Hz content, % of peak plan velocity ==")
    for axis in ("pan", "tilt"):
        pl = make_planner(axis)
        # repo follower
        t, plan, ref, _, _ = run_repo_follower(pl, axis)
        # velocity of reference = first difference of frame-start positions (piecewise-linear ref)
        vref = np.gradient(ref, DT)
        vplan = np.array([pl.sample(min(tk, pl.duration_seconds))[1][1] for tk in t])
        vpk = np.max(np.abs(vplan))
        # 'reference minus plan' band RMS
        row = {"repo(lead 30ms)": band_rms(vref - vplan, RATE, 10, 40) / vpk * 100}
        row2 = {"repo(lead 30ms)": band_rms(vref - vplan, RATE, 40, 240) / vpk * 100}
        for mode in ("fd", "vff"):
            tt, pp, xs, vq = variant_b(pl, axis, mode)
            vv = np.gradient(xs, DT)
            vpl = np.array([pl.sample(min(tk, pl.duration_seconds))[1][1] for tk in tt])
            row[f"B-{mode}"] = band_rms(vv - vpl, RATE, 10, 40) / vpk * 100
            row2[f"B-{mode}"] = band_rms(vv - vpl, RATE, 40, 240) / vpk * 100
            err = xs - pp
            print(f"  {axis} variant B-{mode}: max|x-plan|={np.max(np.abs(err)):.4f} deg, rms={np.sqrt(np.mean(err**2)):.4f} deg")
        print(f"  {axis}: (ref_vel - plan_vel) 10-40 Hz RMS [% of peak v]: " + ", ".join(f"{k} {v:.3f}" for k, v in row.items()))
        print(f"  {axis}: (ref_vel - plan_vel) 40-240 Hz RMS [% of peak v]: " + ", ".join(f"{k} {v:.3f}" for k, v in row2.items()))

    print("\n== 4. quantisation: speed-field quantum vs per-frame staircase (ZOH) ==")
    for axis in ("pan", "tilt"):
        pl = make_planner(axis)
        a_pk = max(abs(pl.sample(x)[1][2]) for x in np.linspace(0, 0.5, 2001))
        k_rpm = GEAR[axis] / 6.0
        step_rpm = a_pk * DT * k_rpm
        print(f"  {axis}: peak plan accel {a_pk:.0f} deg/s^2 -> staircase height per 2 ms frame {step_rpm:.2f} rpm "
              f"vs 1-rpm quantum (uniform quantisation noise rms {1/math.sqrt(12):.2f} rpm = {1/math.sqrt(12)/step_rpm*100:.1f}% of staircase)")


if __name__ == "__main__":
    main()
