#!/usr/bin/env bash
# Start generation slots on the HPC login node; each slot runs on the GPU node through srun.
# Usage: start_slots_hpc.sh <job id> <slots> <visits per slot> <base seed> <tasks> [<server url>]
# tasks: 'inspect touch', 'touch' or 'inspect'. With a server url the model drives and the
# expert labels (DAgger), otherwise the expert drives. Stop with scripts/stop_sims.sh.
job="$1"
slots="$2"
visits="$3"
base_seed="$4"
tasks="$5"
url="${6:-}"
W="$HOME/arm_finetune"
drive=""
if [ -n "$url" ]; then
  drive="smolvla $url"
fi
rm -f "$W/state/PAUSE"
mkdir -p "$W/run"
for slot in $(seq 0 $((slots - 1))); do
  TASKS="$tasks" nohup bash -c "sleep $((slot * 25)); exec srun --jobid=$job --overlap bash -l \
    ws/src/reseq_arm_autonomy/finetune/container/run_slot_hpc.sh $slot $visits $base_seed $drive" \
    > "$W/run/slots_${base_seed}_$slot.log" 2>&1 &
done
echo "started $slots slots, tasks '$tasks', base seed $base_seed"
