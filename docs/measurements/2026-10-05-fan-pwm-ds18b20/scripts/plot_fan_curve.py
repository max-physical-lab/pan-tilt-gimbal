import json
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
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
        "font.size": 10,
    }
)
rows = json.load(open("sweep10.json"))["rows"]
OUT = {("down", 85), ("down", 80)}  # spurious-edge bursts, see report
fig, ax = plt.subplots(figsize=(8.6 / 2.54, 7.2 / 2.54), dpi=600)


def series(k, c, ls, m, lab):
    rs = [r for r in rows if r["dir"] == k and (k, r["duty"]) not in OUT]
    ax.errorbar(
        [r["duty"] for r in rs],
        [r["mean"] for r in rs],
        yerr=[r["sd"] for r in rs],
        color=c,
        ls=ls,
        lw=1.0,
        marker=m,
        ms=3 * pt * 0.6,
        mfc=c if m == "o" else "none",
        mec=c,
        mew=0.75,
        elinewidth=0.5,
        capsize=1.4,
        capthick=0.5,
        label=lab,
    )


series("up", "#0173B2", "-", "o", "Increasing duty")
series("down", "#DE8F05", "--", "s", "Decreasing duty")
ox = [r["duty"] for r in rows if (r["dir"], r["duty"]) in OUT]
oy = [r["mean"] for r in rows if (r["dir"], r["duty"]) in OUT]
ax.plot(ox, oy, ls="none", marker="x", color="#CC78BC", ms=4, mew=0.75, label="Excluded (noise burst)")
ax.set_xlabel("PWM duty cycle (%)", fontsize=11)
ax.set_ylabel("Tach frequency (Hz)", fontsize=11)
ax.set_xlim(0, 100)
ax.set_ylim(0, 500)
ax.xaxis.set_minor_locator(AutoMinorLocator(2))
ax.yaxis.set_minor_locator(AutoMinorLocator(2))
ax.tick_params(labelsize=10)
ax2 = ax.secondary_yaxis("right", functions=(lambda f: f * 30, lambda r: r / 30))
ax2.set_ylabel("Speed (×10³ rpm, 2 pulses/rev assumed)", fontsize=11)
ax2.yaxis.set_major_formatter(lambda v, _: f"{v / 1000:g}")
ax2.tick_params(direction="in", length=3 * pt, labelsize=10, width=0.75)
ax2.yaxis.set_minor_locator(AutoMinorLocator(2))
ax2.tick_params(which="minor", direction="in", length=1.5 * pt, width=0.75)
ax.legend(fontsize=9, frameon=False, loc="upper left")
fig.tight_layout(pad=0.4)
fig.savefig("fan_pwm_curve.pdf")
fig.savefig("fan_pwm_curve.png", dpi=600)
