#!/usr/bin/env bash
# Run the scripted expert on one task in a headless sim (VM) and score it like the evaluation.
# MODEL (environment, default expert) can be still or random.
# Usage: expert_check.sh <variant number> <task> <trials> <seed> <label>
variant=$(printf 'v%02d' "$1")
task="$2"
trials="$3"
seed="$4"
label="$5"
python="$HOME/.venvs/reseq-arm/bin/python"
world="$HOME/arm_worlds/dexterity_$variant.world"
log="$HOME/logs/expert_${label}_$variant"

ulimit -c 0
source "$HOME/gzenv.sh"

kill_everything() {
  pkill -9 -f "/opt/ros/jazzy/|launch_params_|ros2_orin_ws/install|gz sim"
  sleep 3
}

kill_everything
nohup ros2 launch reseq_arm_autonomy gazebo.launch.py gui:=false world:="$world" \
  manager_python:="$python" > "$log.sim.log" 2>&1 < /dev/null &
for _ in $(seq 1 60); do
  if "$python" -m reseq_arm_autonomy.client get_state 2> /dev/null | grep -q '"ready": true'; then
    break
  fi
  sleep 3
done
sleep 8
"$python" -m reseq_arm_autonomy.evaluate --task "$task" --model "${MODEL:-expert}" --trials "$trials" \
  --seed "$seed" --max-steps 45 --label="-$label-$variant" > "$log.$task.log" 2>&1
kill_everything
echo "expert check $label $variant finished, sim processes left: $(pgrep -fc '/opt/ros/[j]azzy/|launch_param[s]_|ros2_orin_ws/instal[l]|gz si[m]')"
