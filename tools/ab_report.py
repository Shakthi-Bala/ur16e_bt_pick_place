#!/usr/bin/env python3
"""Summarize an A/B batch: success rates per tree and scenario, with 95% Wilson
intervals and an exact McNemar test on the paired seeds.

  python3 tools/ab_report.py runs/ab/part_*.csv --out docs/results

Writes summary.md (pasted into the README), ab_chart.png, and ab_trials.csv
(all rows merged).
"""

import argparse
import csv
import math
from collections import Counter, defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# Reference palette (dataviz skill): categorical slots 1-2, text inks, surface.
SERIES = {"recovery": "#2a78d6", "baseline": "#eb6834"}
SURFACE, INK, INK_2, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df"
SCENARIOS = ["nominal", "occluded", "wall", "occluded+wall"]


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
  if n == 0:
    return 0.0, 0.0
  p = k / n
  den = 1 + z * z / n
  mid = (p + z * z / (2 * n)) / den
  half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
  return max(0.0, mid - half), min(1.0, mid + half)


def mcnemar_exact(b: int, c: int) -> float:
  """Two-sided exact p-value for b vs c discordant pairs."""
  n = b + c
  if n == 0:
    return 1.0
  tail = sum(math.comb(n, i) for i in range(0, min(b, c) + 1)) / 2**n
  return min(1.0, 2 * tail)


def load(paths):
  rows = []
  for p in paths:
    with open(p) as f:
      rows += list(csv.DictReader(f))
  for r in rows:
    r["seed"] = int(r["seed"])
    r["placed"] = r["placed"] == "1"
    r["silent"] = r["status"] == "SUCCESS" and not r["placed"]
  return rows


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("csvs", nargs="+")
  ap.add_argument("--out", default="docs/results")
  a = ap.parse_args()
  out = Path(a.out)
  out.mkdir(parents=True, exist_ok=True)
  rows = load(a.csvs)
  rows.sort(key=lambda r: (r["seed"], r["tree"]))

  with open(out / "ab_trials.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=[k for k in rows[0] if k != "silent"], extrasaction="ignore")
    w.writeheader()
    w.writerows(rows)

  by = defaultdict(list)
  for r in rows:
    by[(r["tree"], r["scenario"])].append(r)
    by[(r["tree"], "all")].append(r)

  # Paired comparison on seeds both trees ran.
  placed = {(r["seed"], r["tree"]): r["placed"] for r in rows}
  seeds = sorted({s for s, t in placed if (s, "recovery") in placed and (s, "baseline") in placed})
  only_rec = sum(placed[(s, "recovery")] and not placed[(s, "baseline")] for s in seeds)
  only_base = sum(placed[(s, "baseline")] and not placed[(s, "recovery")] for s in seeds)
  p = mcnemar_exact(only_rec, only_base)

  lines = [f"**{len(seeds)} random scenes, each run with both trees** (same seed = same scene).", "",
           "| Scenario | Scenes | Baseline placed | Recovery placed |", "|---|---:|---:|---:|"]
  for sc in SCENARIOS + ["all"]:
    cells = []
    n = len(by[("recovery", sc)])
    if n == 0:
      continue
    for tree in ["baseline", "recovery"]:
      rs = by[(tree, sc)]
      k = sum(r["placed"] for r in rs)
      lo, hi = wilson(k, len(rs))
      cells.append(f"{k}/{len(rs)} = **{100 * k / len(rs):.0f}%** ({100 * lo:.0f}-{100 * hi:.0f})")
    label = "**All**" if sc == "all" else sc
    lines.append(f"| {label} | {n} | {cells[0]} | {cells[1]} |")
  silent = {t: sum(r["silent"] for r in by[(t, "all")]) for t in ["baseline", "recovery"]}
  lines += ["", "Percentages with 95% Wilson intervals. "
            f"Paired seeds: recovery placed and baseline did not in {only_rec}, "
            f"the reverse in {only_base} (exact McNemar p = {p:.2g}). "
            f"Silent failures (tree reported SUCCESS, object not placed): "
            f"baseline {silent['baseline']}, recovery {silent['recovery']}."]

  # Why the recovery tree still failed.
  fails = Counter()
  for r in by[("recovery", "all")]:
    if not r["placed"]:
      codes = [f.split(":")[-1] for f in r["failures"].split()]
      fails[codes[-1] if codes else "unknown"] += 1
  if fails:
    lines += ["", "Recovery-tree failures by last failing check: " +
              ", ".join(f"{k} {v}" for k, v in fails.most_common()) + "."]
  (out / "summary.md").write_text("\n".join(lines) + "\n")
  print("\n".join(lines))

  # --- chart: grouped bars per scenario, Wilson whiskers --------------------
  groups = [sc for sc in SCENARIOS if by[("recovery", sc)]] + ["all"]
  fig, ax = plt.subplots(figsize=(8.4, 3.9), dpi=160)
  fig.patch.set_facecolor(SURFACE)
  ax.set_facecolor(SURFACE)
  width = 0.36
  for i, tree in enumerate(["baseline", "recovery"]):
    for j, sc in enumerate(groups):
      rs = by[(tree, sc)]
      k, n = sum(r["placed"] for r in rs), len(rs)
      rate = k / n
      lo, hi = wilson(k, n)
      x = j + (i - 0.5) * (width + 0.03)
      ax.bar(x, 100 * rate, width, color=SERIES[tree], zorder=2,
             label=f"{tree} tree" if j == 0 else None)
      ax.plot([x, x], [100 * lo, 100 * hi], color=INK_2, lw=1.2, zorder=3)
      ax.text(x, 100 * hi + 2, f"{100 * rate:.0f}%", ha="center", va="bottom",
              fontsize=8.5, color=INK)
  ax.set_xticks(range(len(groups)))
  ax.set_xticklabels([f"{'all scenes' if g == 'all' else g}\n(n={len(by[('recovery', g)])})"
                      for g in groups], fontsize=9, color=INK_2)
  ax.set_ylim(0, 112)
  ax.set_yticks([0, 25, 50, 75, 100])
  ax.set_yticklabels([f"{v}%" for v in [0, 25, 50, 75, 100]], fontsize=8.5, color=INK_2)
  ax.grid(axis="y", color=GRID, lw=0.8, zorder=0)
  for s in ["top", "right", "left"]:
    ax.spines[s].set_visible(False)
  ax.spines["bottom"].set_color(GRID)
  ax.tick_params(length=0)
  ax.set_title("Objects placed, by scenario (whiskers: 95% Wilson interval)", fontsize=10.5,
               color=INK, loc="left", pad=12)
  leg = ax.legend(frameon=False, fontsize=9, loc="upper left", bbox_to_anchor=(0.0, 1.0), ncol=2)
  for t in leg.get_texts():
    t.set_color(INK)
  fig.tight_layout()
  fig.savefig(out / "ab_chart.png", facecolor=SURFACE)
  print(f"wrote {out}/summary.md, ab_chart.png, ab_trials.csv")


if __name__ == "__main__":
  main()
