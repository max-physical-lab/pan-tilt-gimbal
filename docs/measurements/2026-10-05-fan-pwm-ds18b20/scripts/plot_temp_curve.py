import json
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import AutoMinorLocator

pt = 72 / 25.4
K = 5  # moving average: K points before and after (11-sample window, valid reads only)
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
D = json.load(open("templog.json"))
rows = D["rows"]
ok = [r for r in rows if r["temp_c"] is not None]
bad = [r for r in rows if r["temp_c"] is None]
ma = []
for r in ok:
    w = [q["temp_c"] for q in ok if abs(q["i"] - r["i"]) <= K]
    ma.append(sum(w) / len(w))
fig, ax = plt.subplots(figsize=(17.8 / 2.54, 7.0 / 2.54), dpi=600)
ax.plot(
    [r["t"] for r in ok],
    [r["temp_c"] for r in ok],
    ls="none",
    marker="o",
    ms=1.8,
    mfc="#0173B2",
    mec="none",
    label=f"Valid reads (n = {len(ok)})",
)
ax.plot([r["t"] for r in ok], ma, color="#DE8F05", ls="--", lw=1.0, label=f"Moving average (±{K} samples)")
lo = min(r["temp_c"] for r in ok)
hi = max(r["temp_c"] for r in ok)
pad = max(0.25, (hi - lo) * 0.25)
ymin = lo - pad - 0.35
ax.set_ylim(ymin, hi + pad)
ax.plot(
    [r["t"] for r in bad],
    [ymin + 0.17] * len(bad),
    ls="none",
    marker="v",
    ms=3 * pt * 0.6,
    mfc="#CC78BC",
    mec="#CC78BC",
    label=f"Failed reads (n = {len(bad)})",
)
ax.set_xlim(0, 600)
ax.set_xlabel("Time (s)", fontsize=11)
ax.set_ylabel("Temperature (°C)", fontsize=11)
ax.xaxis.set_minor_locator(AutoMinorLocator(2))
ax.yaxis.set_minor_locator(AutoMinorLocator(2))
ax.tick_params(labelsize=10)
ax.legend(fontsize=9, frameon=False, loc="upper right", ncol=3)
fig.tight_layout(pad=0.4)
fig.savefig("temp_curve.pdf")
fig.savefig("temp_curve.png", dpi=600)
print(len(ok), len(bad), {s: sum(1 for r in rows if r["status"] == s) for s in set(r["status"] for r in rows)})
