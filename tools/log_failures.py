#!/usr/bin/env python3
"""Turn simulated trials that hit failures into regression rows.

Every recovery-tree trial with at least one failure event becomes a row in
test/failure_log.csv: the backend outcomes it recorded, and how the tree
handled them (recovered, or safe stop). CI replays each row through the
scripted robot, so a tree change that alters how a known failure is handled
fails a test and has to be looked at.

  python3 tools/log_failures.py docs/results/ab_trials.csv [--tree recovery]
"""

import argparse
import csv
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
LOG = REPO / "test" / "failure_log.csv"


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("trials")
  ap.add_argument("--tree", default="recovery")
  a = ap.parse_args()

  existing = list(csv.DictReader(open(LOG)))
  known = {(r["tree"], r["outcomes"]) for r in existing}
  next_id = 1 + max(int(r["id"][1:]) for r in existing)

  added = []
  for r in csv.DictReader(open(a.trials)):
    if r["tree"] != a.tree or not r["failures"].strip():
      continue
    key = (r["tree"], r["outcomes"])
    if key in known:
      continue
    known.add(key)
    steps = r["failures"].split()
    handled = "recovered" if r["status"] == "SUCCESS" else "safe stop"
    added.append({
        "id": f"F{next_id:03d}",
        "source": f"sim:seed={r['seed']}",
        "tree": r["tree"],
        "outcomes": r["outcomes"],
        "expect_status": r["status"],
        "expect_safe_stop": r["safe_stop"],
        "description": f"{r['scenario']}: {' -> '.join(s.split(':')[-1] for s in steps)} ({handled})",
    })
    next_id += 1

  with open(LOG, "a", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(existing[0].keys()), lineterminator="\n")
    w.writerows(added)
  print(f"added {len(added)} rows to {LOG.relative_to(REPO)} ({len(existing) + len(added)} total)")


if __name__ == "__main__":
  main()
