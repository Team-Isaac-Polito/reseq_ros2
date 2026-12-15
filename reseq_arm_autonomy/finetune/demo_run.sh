#!/usr/bin/env bash
# Record demo clips on the VM: one headless sim with a third-person camera, one 1-trial
# evaluation per clip.
# Usage: demo_run.sh <variant> <server url> <task:seed:name> [<task:seed:name> ...]
# Example: demo_run.sh v02 http://127.0.0.1:8002 inspect:5:ins1 touch:7:tou1
# Output: ~/demo_raw/<name>.frames/ and friends, then run demo_compose.py.
variant="$1"
url="$2"
shift 2
python="$HOME/.venvs/reseq-arm/bin/python"
here="$(dirname "$(readlink -f "$0")")"
world="$HOME/arm_worlds/demo_$variant.world"
# The demo world is the normal world plus an invisible third-person camera.
PYTHONPATH="$here/.." python3 - "$HOME/arm_worlds/dexterity_$variant.world" "$world" <<PY
import sys
from pathlib import Path
from reseq_arm_autonomy import demo_tools

Path(sys.argv[2]).write_text(demo_tools.add_demo_camera(Path(sys.argv[1]).read_text()))
PY

ulimit -c 0
source "$HOME/gzenv.sh"

kill_everything() {
  pkill -9 -f "/opt/ros/jazzy/|launch_params_|ros2_orin_ws/install|gz sim"
  sleep 3
}

kill_everything
# The Gazebo window is open on the desktop for whoever watches. It is too slow to record while
# a trial runs, so the video comes from the demo camera instead.
nohup ros2 launch reseq_arm_autonomy gazebo.launch.py gui:=true world:="$world" \
  manager_python:="$python" > "$HOME/logs/demo_$variant.sim.log" 2>&1 < /dev/null &
nohup ros2 run ros_gz_bridge parameter_bridge /demo_cam@sensor_msgs/msg/Image[gz.msgs.Image \
  > "$HOME/logs/demo_$variant.bridge.log" 2>&1 < /dev/null &
for _ in $(seq 1 60); do
  if "$python" -m reseq_arm_autonomy.client get_state 2> /dev/null | grep -q '"ready": true'; then
    break
  fi
  sleep 3
done
sleep 10
for clip in "$@"; do
  IFS=: read -r task seed name <<< "$clip"
  bash "$here/demo_clip.sh" "$task" "$seed" "$url" "$name"
done
kill_everything
echo "demo finished, sim processes left: $(pgrep -fc '/opt/ros/[j]azzy/|launch_param[s]_|ros2_orin_ws/instal[l]|gz si[m]')"
