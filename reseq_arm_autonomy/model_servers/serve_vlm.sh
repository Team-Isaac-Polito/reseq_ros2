#!/usr/bin/env bash
# Start the Qwen3-VL-8B-Instruct server (vLLM, OpenAI compatible) inside a GPU allocation.
# Usage: srun --jobid=<id> --overlap bash -l serve_vlm.sh [gpu_memory_utilization]
# The server listens on 127.0.0.1 only; the port comes from the job id.
set -euo pipefail
: "${SLURM_JOB_ID:?Run this inside your GPU allocation}"

W="$HOME/arm_zero_shot"
util="${1:-0.85}"
# One more than the LAP port, so both servers can run on the same node.
port="${VLM_PORT:-$((20001 + SLURM_JOB_ID % 10000))}"
run="$W/run/vlm-$SLURM_JOB_ID"
mkdir -p "$run"

export HF_HOME="$W/hf_cache"
export XDG_CACHE_HOME="$W/cache"
export VLLM_CACHE_ROOT="$W/cache/vllm"

nohup "$W/envs/vlm/bin/vllm" serve "$W/qwen3-vl-8b" \
  --served-model-name qwen3-vl-8b --host 127.0.0.1 --port "$port" \
  --dtype bfloat16 --max-model-len 8192 --gpu-memory-utilization "$util" \
  --limit-mm-per-prompt '{"image": 1}' \
  > "$run/serve.log" 2>&1 < /dev/null &
echo "$!" > "$run/pid"
echo "$port" > "$W/run/current-vlm-port"
echo "Starting VLM pid $(cat "$run/pid"), log $run/serve.log"

for _ in $(seq 1 180); do
  if curl -sf "http://127.0.0.1:$port/v1/models" > /dev/null 2>&1; then
    echo "Ready on http://127.0.0.1:$port"
    # Slurm kills the processes of a job step when the step ends, so this script stays
    # alive as long as the server runs. Start it with nohup from the login node.
    wait "$(cat "$run/pid")"
    exit 0
  fi
  if ! kill -0 "$(cat "$run/pid")" 2>/dev/null; then
    echo "The server stopped. Last log lines:"
    tail -n 40 "$run/serve.log"
    exit 1
  fi
  sleep 5
done
echo "Timed out waiting for the server; see $run/serve.log"
exit 1
