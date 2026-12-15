#!/usr/bin/env bash
# Start the SmolVLA server in the background inside a GPU allocation:
#   nohup srun --jobid=<id> --overlap bash -l serve_smolvla.sh <checkpoint dir> &
# Port: 20000 + job id mod 10000 + 2 (LAP uses +0, the VLM +1). Binds 127.0.0.1 only.
set -euo pipefail
: "${SLURM_JOB_ID:?Run this inside your GPU allocation}"
checkpoint="$1"
W="$HOME/arm_finetune"
port="${SMOLVLA_PORT:-$((20002 + SLURM_JOB_ID % 10000))}"
export HF_HOME="$W/cache/hf"
export XDG_CACHE_HOME="$W/cache"
export PYTHONPATH="$W/src"
mkdir -p "$W/run"
echo "$port" > "$W/run/current-smolvla-port"
echo "SmolVLA server on 127.0.0.1:$port, log $W/run/serve_$SLURM_JOB_ID.log"
exec "$W/env/bin/python" "$W/scripts/smolvla_server.py" --checkpoint "$checkpoint" --port "$port" \
  > "$W/run/serve_$SLURM_JOB_ID.log" 2>&1
