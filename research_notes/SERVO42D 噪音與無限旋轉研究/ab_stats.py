#!/usr/bin/env python3
"""Non-parametric A/B statistics, run scheduling and power simulation for gimbal path metrics.

  uv run --with numpy --with scipy python ab_stats.py schedule --conds A,B --blocks 12 --seed 7
  uv run --with numpy --with scipy python ab_stats.py compare a.txt b.txt [--paired] [--lower-better] [--tail 4.0]
  uv run --with numpy --with scipy python ab_stats.py power --pool pool.txt --n 6,10,15,20,30 \
         [--rel-shift 0.2] [--tail-rate-b 0.05] [--tail-thr 4.0] [--sims 4000]

Input files: one number per line (one metric value per path, in run order).  Lower metric = better.
Design assumptions: the units of analysis are PATHS (not encoder samples); paths of one condition are
collected in randomised AB/BA blocks so drift hits both conditions equally.
"""
from __future__ import annotations

import argparse
import sys

import numpy as np
from scipy import stats


def load(path: str) -> np.ndarray:
    return np.array([float(l.split(",")[-1]) for l in open(path) if l.strip() and not l.startswith("#")])


def schedule(conds: list[str], blocks: int, seed: int) -> list[list[str]]:
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(blocks):
        order = list(conds)
        rng.shuffle(order)  # randomised order inside each block: A B / B A
        out.append(order)
    return out


def hodges_lehmann(a: np.ndarray, b: np.ndarray, paired: bool) -> float:
    if paired:
        d = b - a
        w = [(d[i] + d[j]) / 2 for i in range(len(d)) for j in range(i, len(d))]  # Walsh averages
        return float(np.median(w))
    return float(np.median((b[None, :] - a[:, None]).ravel()))


def boot_ci(a, b, paired, n_boot=5000, seed=0):
    rng = np.random.default_rng(seed)
    est = []
    for _ in range(n_boot):
        if paired:
            idx = rng.integers(0, len(a), len(a))
            est.append(np.median(b[idx] - a[idx]))  # median of paired differences (cheap, robust)
        else:
            est.append(np.median(rng.choice(b, len(b))) - np.median(rng.choice(a, len(a))))
    return tuple(np.percentile(est, [2.5, 97.5]))


def cliffs_delta(a, b):
    gt = (b[None, :] > a[:, None]).sum()
    lt = (b[None, :] < a[:, None]).sum()
    return float((gt - lt) / (len(a) * len(b)))


def summary(x: np.ndarray, tail_thr: float | None):
    s = {"n": len(x), "median": float(np.median(x)), "p90": float(np.percentile(x, 90)), "max": float(x.max()),
         "iqr": float(np.subtract(*np.percentile(x, [75, 25])))}
    if tail_thr is not None:
        s["tail_rate"] = float(np.mean(x > tail_thr))
        s["tail_n"] = int(np.sum(x > tail_thr))
    return s


def compare(a, b, paired, tail_thr):
    out = {"A": summary(a, tail_thr), "B": summary(b, tail_thr)}
    out["HL_shift_B_minus_A"] = hodges_lehmann(a, b, paired)
    lo, hi = boot_ci(a, b, paired)
    out["bootstrap95_median_diff"] = [float(lo), float(hi)]
    out["rel_change_of_median_pct"] = float((np.median(b) / np.median(a) - 1) * 100)
    if paired:
        out["wilcoxon_p"] = float(stats.wilcoxon(a, b).pvalue)
        out["paired_sign_count_B_lower"] = int(np.sum(b < a))
    else:
        out["mannwhitney_p"] = float(stats.mannwhitneyu(a, b, alternative="two-sided").pvalue)
    out["cliffs_delta_B_vs_A"] = cliffs_delta(a, b)
    if tail_thr is not None:
        table = [[int(np.sum(a > tail_thr)), int(np.sum(a <= tail_thr))], [int(np.sum(b > tail_thr)), int(np.sum(b <= tail_thr))]]
        out["tail_fisher_p"] = float(stats.fisher_exact(table).pvalue)
    return out


def power(pool, ns, rel_shift, tail_b, tail_thr, sims, seed=0):
    rng = np.random.default_rng(seed)
    pool = np.asarray(pool)
    good, bad = pool[pool <= tail_thr], pool[pool > tail_thr]
    tail_a = len(bad) / len(pool)
    rows = []
    for n in ns:
        hit = {"shift_MWU": 0, "tail_fisher": 0, "shift_and_tail_either": 0}
        for _ in range(sims):
            a = rng.choice(pool, n)
            if rel_shift:  # whole distribution scaled
                b = rng.choice(pool, n) * (1 - rel_shift)
            else:  # only the stall tail is reduced
                b = np.where(rng.random(n) < tail_b, rng.choice(bad, n) if len(bad) else rng.choice(pool, n), rng.choice(good, n))
            p1 = stats.mannwhitneyu(a, b, alternative="two-sided").pvalue
            ta, tb = np.sum(a > tail_thr), np.sum(b > tail_thr)
            p2 = stats.fisher_exact([[ta, n - ta], [tb, n - tb]]).pvalue
            hit["shift_MWU"] += p1 < 0.05
            hit["tail_fisher"] += p2 < 0.05
            hit["shift_and_tail_either"] += (p1 < 0.05) or (p2 < 0.05)
        rows.append((n, {k: v / sims for k, v in hit.items()}))
    return tail_a, rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("schedule")
    s.add_argument("--conds", default="A,B")
    s.add_argument("--blocks", type=int, default=12)
    s.add_argument("--seed", type=int, default=1)
    c = sub.add_parser("compare")
    c.add_argument("a"), c.add_argument("b")
    c.add_argument("--paired", action="store_true")
    c.add_argument("--tail", type=float)
    p = sub.add_parser("power")
    p.add_argument("--pool", required=True)
    p.add_argument("--n", default="6,10,15,20,30")
    p.add_argument("--rel-shift", type=float, default=0.0)
    p.add_argument("--tail-rate-b", type=float, default=0.05)
    p.add_argument("--tail-thr", type=float, required=True)
    p.add_argument("--sims", type=int, default=3000)
    args = ap.parse_args(argv)
    if args.cmd == "schedule":
        for i, blk in enumerate(schedule(args.conds.split(","), args.blocks, args.seed), 1):
            print(i, " ".join(blk))
    elif args.cmd == "compare":
        import json
        print(json.dumps(compare(load(args.a), load(args.b), args.paired, args.tail), indent=1))
    else:
        tail_a, rows = power(load(args.pool), [int(v) for v in args.n.split(",")], args.rel_shift, args.tail_rate_b, args.tail_thr, args.sims)
        print(f"pool tail rate (> {args.tail_thr}) = {tail_a:.3f}; scenario: " +
              (f"whole distribution -{args.rel_shift * 100:.0f}%" if args.rel_shift else f"tail rate -> {args.tail_rate_b}"))
        for n, r in rows:
            print(f"n={n:>3} per condition  " + "  ".join(f"{k}={v:.2f}" for k, v in r.items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
