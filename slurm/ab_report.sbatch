#!/bin/bash
# Merge the A/B parts, compute the summary + chart, post it to Discord.
#   sbatch --dependency=afterany:<array job id> slurm/ab_report.sbatch
#SBATCH -J urbt_ab_report
#SBATCH -p short
#SBATCH -n 1
#SBATCH -c 1
#SBATCH --mem=2G
#SBATCH -t 00:20:00
#SBATCH -o runs/slurm/%x_%j.out

set -eo pipefail
cd "${SLURM_SUBMIT_DIR:-$(dirname "$0")/..}"
[ -f .env.sh ] && source .env.sh
set -u  # only after activation: the ROS conda hooks read unset variables
# Mesa needs a writable runtime dir; jobs inherit the login node's /run/user path.
export XDG_RUNTIME_DIR=$(mktemp -d)
python3 tools/ab_report.py runs/ab/part_*.csv --out docs/results
python3 tools/notify.py --title "A/B experiment finished" --color green \
  "$(cat docs/results/summary.md)" docs/results/ab_chart.png || true
