#!/usr/bin/env bash
# Preflight on the VM: headless sim, true-pose log, expert trials (2 Touch, 1 Inspect).
# Keeps the task folders (wrist frames, events) for the report. Usage: preflight_run.sh <seed>
seed="$1"
here="$(cd "$(dirname "$0")" && pwd)"
python="$HOME/.venvs/reseq-arm/bin/python"
world="$HOME/arm_worlds/dexterity_v02.world"
out="$HOME/preflight"

ulimit -c 0
source "$HOME/gzenv.sh"

kill_everything() {
  pkill -9 -f "/opt/ros/jazzy/|launch_params_|ros2_orin_ws/install|gz sim"
  sleep 3
}

kill_everything
mkdir -p "$out"
nohup ros2 launch reseq_arm_autonomy gazebo.launch.py gui:=false world:="$world" \
  manager_python:="$python" > "$out/sim.log" 2>&1 < /dev/null &
for _ in $(seq 1 60); do
  if "$python" -m reseq_arm_autonomy.client get_state 2> /dev/null | grep -q '"ready": true'; then
    break
  fi
  sleep 3
done
sleep 8
nohup "$python" "$here/truth_log.py" "$out/truth.jsonl" > "$out/truth.log" 2>&1 &
logger=$!
shift
if [ $# -eq 0 ]; then set -- "touch 2" "inspect 1"; fi
for task_trials in "$@"; do
  read -r task count <<< "$task_trials"
  "$python" -m reseq_arm_autonomy.evaluate --task "$task" --model expert --trials "$count" \
    --seed "$seed" --max-steps 45 --label="-preflight-$task" > "$out/eval_$task.log" 2>&1
done
kill "$logger"
kill_everything
echo "preflight finished, sim processes left: $(pgrep -fc '/opt/ros/[j]azzy/|launch_param[s]_|ros2_orin_ws/instal[l]|gz si[m]')"
