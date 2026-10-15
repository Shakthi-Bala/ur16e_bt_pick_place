#!/bin/bash
# A/B experiment: both trees on the same random scenes, split across an array.
#
#   sbatch --array=0-7 slurm/ab_batch.sbatch            # seeds 1000..1199, 25 per task
#
# Seeds 0-29 were used while debugging the stack, so the reported numbers come
# from a held-out range (SEED_OFFSET, default 1000).
#   SEEDS_PER_TASK=50 sbatch --array=0-3 slurm/ab_batch.sbatch
#
# Each task writes runs/ab/part_<task>.csv; slurm/ab_report.sbatch merges them.
#SBATCH -J urbt_ab
#SBATCH -p short
#SBATCH -n 1
#SBATCH -c 1
#SBATCH --mem=4G
#SBATCH -t 02:00:00
#SBATCH -o runs/slurm/%x_%A_%a.out

set -eo pipefail
cd "${SLURM_SUBMIT_DIR:-$(dirname "$0")/..}"
[ -f .env.sh ] && source .env.sh  # local env (ROS 2 + MuJoCo + EGL), untracked
set -u  # only after activation: the ROS conda hooks read unset variables
# Mesa needs a writable runtime dir; jobs inherit the login node's /run/user path.
export XDG_RUNTIME_DIR=$(mktemp -d)

N=${SEEDS_PER_TASK:-25}
TASK=${SLURM_ARRAY_TASK_ID:-0}
FROM=$((${SEED_OFFSET:-1000} + TASK * N))
mkdir -p runs/ab
./build/sim/urbt_sim batch --seeds "$FROM:$((FROM + N))" --trees recovery,baseline \
  --out "runs/ab/part_${TASK}.csv"
