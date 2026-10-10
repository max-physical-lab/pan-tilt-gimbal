"""Tach frequency vs. PWM duty at three supply voltages (raw 20 Hz lab-page samples -> settled points)."""

import matplotlib
import pandas as pd
from matplotlib.lines import Line2D

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import AutoMinorLocator

pt = 72 / 25.4
plt.rcParams.update(
    {
        "font.family": "Times New Roman",
        "mathtext.fontset": "stix",
        "pdf.fonttype": 42,
        "axes.linewidth": 0.75,
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.major.size": 3 * pt,
        "ytick.major.size": 3 * pt,
        "xtick.minor.size": 1.5 * pt,
        "ytick.minor.size": 1.5 * pt,
        "xtick.major.width": 0.75,
        "ytick.major.width": 0.75,
        "xtick.minor.width": 0.75,
        "ytick.minor.width": 0.75,
        "xtick.top": True,
        "ytick.right": True,
        "font.size": 10,
    }
)
MIN_RUN, SETTLED = 6, 10  # a duty held >= 0.3 s; keep up to its last 0.5 s (the FG window is 0.5 s)
BIN = 2.5
MIN_POINTS_FOR_LINE = 8
STYLE = {
    4.93: ("#0173B2", "-", "o"),
    6.14: ("#DE8F05", "--", "s"),
    9.10: ("#029E73", ":", "^"),
    10.9: ("#CC78BC", "-.", "D"),
    12.0: ("#ECE133", (0, (8, 2)), "v"),
}
# The page exported every sample after the 9.1 V block under "9.10"; the supply was then raised to
# 10.9 V and 12 V. The two later down-sweeps start where the duty jumps back up to ~99 % after a long
# 0 % hold (samples 3975 and 4512 of the 9.10 block), so they are relabelled by that position.
RELABEL_FROM = {3975: 10.9, 4512: 12.0}

raw = pd.read_csv("fan_voltage_sweeps.csv")
position = raw.groupby("voltage_V").cumcount()
exported = raw.voltage_V.copy()
for start, volt in sorted(RELABEL_FROM.items()):
    raw.loc[(exported == 9.10) & (position >= start), "voltage_V"] = volt
raw = raw.sort_values("voltage_V", kind="stable", key=lambda v: v.map({k: i for i, k in enumerate(STYLE)}))
points = []
for volt, g in raw.groupby("voltage_V", sort=False):
    run = (g.pwm_pct != g.pwm_pct.shift()).cumsum()
    for _, r in g.groupby(run):
        if len(r) >= MIN_RUN:
            tail = r.iloc[-SETTLED:]
            points.append((volt, r.pwm_pct.iloc[0], tail.fg_a_hz.mean(), tail.fg_b_hz.mean()))
pts = pd.DataFrame(points, columns=["volt", "duty", "a", "b"])
pts.to_csv("settled_points.csv", index=False)


def binned(g: pd.DataFrame, col: str) -> pd.DataFrame:
    bins = (g.duty // BIN) * BIN + BIN / 2
    return g.groupby(bins)[col].median().reset_index().rename(columns={"duty": "x", col: "y"})


fig, ax = plt.subplots(figsize=(17.8 / 2.54, 9.0 / 2.54), dpi=600)
for volt, (color, ls, _) in STYLE.items():
    g = pts[pts.volt == volt]
    for col, fan, marker, line, fill in (("a", "A", "o", "-", True), ("b", "B", "s", "--", False)):
        ax.plot(
            g.duty, g[col], ls="none", marker=marker, ms=3 * pt * 0.45, mfc=color if fill else "none",
            mec=color, mew=0.5, alpha=0.55,
        )
        if len(g) >= MIN_POINTS_FOR_LINE:  # two or five points do not make a curve
            m = binned(g, col)
            ax.plot(m.x, m.y, color=color, ls=line, lw=1.0)
ax.set_xlabel("PWM duty cycle (%)", fontsize=11)
ax.set_ylabel("Tach frequency (Hz)", fontsize=11)
ax.set_xlim(0, 100)
ax.set_ylim(0, 600)
ax.xaxis.set_minor_locator(AutoMinorLocator(2))
ax.yaxis.set_minor_locator(AutoMinorLocator(2))
ax.tick_params(labelsize=10, which="both")
handles = [
    Line2D([], [], color=c, lw=3.0, label=f"{v:g} V (n = {(pts.volt == v).sum()})")
    for v, (c, _, _) in STYLE.items()
] + [
    Line2D([], [], color="k", ls="-", marker="o", ms=3 * pt * 0.45, lw=1.0, label="Fan A (GPIO21)"),
    Line2D([], [], color="k", ls="--", marker="s", mfc="none", ms=3 * pt * 0.45, lw=1.0, label="Fan B (GPIO20)"),
]
ax.legend(handles=handles, fontsize=9, frameon=False, loc="upper left", ncol=2, columnspacing=1.2, handlelength=2.6, markerscale=1.0)
ax2 = ax.secondary_yaxis("right", functions=(lambda f: f * 30, lambda r: r / 30))
ax2.set_ylabel("Speed (×10³ rpm, 2 pulses/rev assumed)", fontsize=11)
ax2.yaxis.set_major_formatter(lambda v, _: f"{v / 1000:g}")
ax2.tick_params(direction="in", length=3 * pt, labelsize=10, width=0.75)
ax2.yaxis.set_minor_locator(AutoMinorLocator(2))
ax2.tick_params(which="minor", direction="in", length=1.5 * pt, width=0.75)
fig.tight_layout(pad=0.4)
fig.savefig("fan_voltage_sweeps.pdf")
fig.savefig("fan_voltage_sweeps.png", dpi=600)

# summary used in the caption
rows = []
for volt in STYLE:
    g = pts[pts.volt == volt]
    start = g[g.a > 5].duty.min()
    top = g[g.duty >= 98]
    rows.append((volt, len(g), start, top.a.median(), top.b.median(), g.a.max(), g.b.max()))
print(pd.DataFrame(rows, columns=["V", "n", "A starts >5 Hz at duty", "A @>=98%", "B @>=98%", "A max", "B max"]).round(1).to_string(index=False))
