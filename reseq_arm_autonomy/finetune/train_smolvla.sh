#!/usr/bin/env bash
# Fine-tune SmolVLA on the converted dataset. Run inside a GPU allocation:
#   nohup srun --jobid=<id> --overlap bash -l train_smolvla.sh <dataset> <run> <steps> <batch> [init] &
# init: a pretrained_model folder to warm start from (default: the SmolVLA base).
# Output: ~/arm_finetune/checkpoints/<run>, log: ~/arm_finetune/run/train_<run>.log
set -euo pipefail
dataset="$1"
run="$2"
steps="$3"
batch="$4"
W="$HOME/arm_finetune"
init="${5:-$W/base_smolvla}"
export HF_HOME="$W/cache/hf"
export XDG_CACHE_HOME="$W/cache"
export PYTHONPATH="$W/src"
mkdir -p "$W/run"

"$W/env/bin/python" "$W/scripts/prepare_base.py" --out "$W/base_smolvla"
rm -rf "$W/checkpoints/$run"
"$W/env/bin/lerobot-train" \
  --policy.path="$init" \
  --policy.device=cuda \
  --dataset.repo_id="local/$(basename "$dataset")" \
  --dataset.root="$dataset" \
  --batch_size="$batch" \
  --steps="$steps" \
  --save_freq=$((steps / 4)) \
  --num_workers=8 \
  --output_dir="$W/checkpoints/$run" \
  --job_name="$run" \
  > "$W/run/train_$run.log" 2>&1
echo "training $run finished"
