#!/usr/bin/env bash
# Record one demo trial on the VM: the third-person demo camera while arm_eval runs one trial.
# The sim must already be running with the demo camera and its bridge (see demo_run.sh).
# Usage: demo_clip.sh <task> <seed> <server url> <name>
# EVAL_ARGS (environment) adds options to arm_eval, for example EVAL_ARGS=--touch-guard.
# Output in ~/demo_raw: <name>.frames/ (jpg per frame), <name>.eval.log, <name>.start
task="$1"
seed="$2"
url="$3"
name="$4"
here="$(dirname "$(readlink -f "$0")")"
python="$HOME/.venvs/reseq-arm/bin/python"
out="$HOME/demo_raw"
mkdir -p "$out"
rm -rf "$out/$name.frames" "$out/$name.overlay"
echo "$task $seed ${DEMO_CAMERA_STYLE:-wide}" > "$out/$name.meta"

source "$HOME/gzenv.sh"
request=$("$python" -m reseq_arm_autonomy.demo_tools "$task" "$seed" "${DEMO_CAMERA_STYLE:-wide}")
gz service -s /world/dexterity/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 3000 --req "$request" > "$out/$name.camera.log" 2>&1
sleep 2

/usr/bin/python3 "$here/demo_record.py" "$out/$name.frames" > "$out/$name.record.log" 2>&1 &
recorder=$!
sleep 2
date +%s.%N > "$out/$name.start"
"$python" -m reseq_arm_autonomy.evaluate --task "$task" --model smolvla --url "$url" \
  --trials 1 --seed "$seed" --max-steps 60 $EVAL_ARGS --no-stow --label="-demo-$name" > "$out/$name.eval.log" 2>&1
sleep 2
kill -INT "$recorder"
wait "$recorder"
echo "$(ls "$out/$name.frames" | wc -l) frames"
grep -h "trial \|results:" "$out/$name.eval.log"
