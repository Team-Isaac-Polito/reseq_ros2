#!/usr/bin/env bash
# One generation slot on the HPC GPU node: visit after visit with the expert, until stopped.
# Several slots run side by side (own ROS domain, gz partition and API port per slot).
# Usage: nohup srun --jobid=<id> --overlap bash -l run_all_hpc.sh <slot> <visits> <base seed> &
# Stop after the current visit:  touch ~/arm_finetune/state/PAUSE
slot="$1"
visits="$2"
base_seed="$3"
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
  echo "$(date +%H:%M) slot $slot visit $n variant $variant seed $seed"
  bash "$here/visit_hpc.sh" "$slot" "$variant" 10 "$seed" expert
  touch "$marker"
done
