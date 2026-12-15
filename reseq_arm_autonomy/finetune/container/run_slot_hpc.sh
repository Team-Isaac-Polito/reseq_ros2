#!/usr/bin/env bash
# One generation slot on the HPC GPU node: visit after visit until stopped.
# Several slots run side by side (own ROS domain, gz partition and API port per slot).
# Usage: nohup srun --jobid=<id> --overlap bash -l run_slot_hpc.sh <slot> <visits> <base seed> \
#          [expert|smolvla] [server url] &
# With smolvla the model drives and the expert labels (DAgger); failed episodes are kept.
# Stop after the current visit:  touch ~/arm_finetune/state/PAUSE
slot="$1"
visits="$2"
base_seed="$3"
drive="${4:-expert}"
url="${5:-}"
W="$HOME/arm_finetune"
here="$W/ws/src/reseq_arm_autonomy/finetune/container"
mkdir -p "$W/state"

for n in $(seq 0 $((visits - 1))); do
  variant=$(( (n * 3 + slot * 7) % 10 ))
  seed=$((base_seed + 100 * slot + n))
  marker="$W/state/hpc_${base_seed}_${slot}_$n.done"
  if [ -e "$marker" ]; then
    continue
  fi
  if [ -e "$W/state/PAUSE" ]; then
    echo "paused"
    exit 0
  fi
  echo "$(date +%H:%M) slot $slot visit $n variant $variant seed $seed drive $drive"
  bash "$here/visit_hpc.sh" "$slot" "$variant" 10 "$seed" "$drive" "$url"
  touch "$marker"
done
