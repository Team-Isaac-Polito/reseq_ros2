#!/usr/bin/env bash
# Generate the training data: several rounds over the 10 training world variants
# (v00 to v09; v10 and v11 are kept for testing). One visit = one sim start.
# Usage: run_all.sh "5 10 10 5"   (episodes per task and visit, one number per round)
# Finished visits are remembered, so the script can be started again after a stop.
# Pause with: touch ~/arm_gen_state/PAUSE   (it stops before the next visit)
rounds="${1:-5 10 10 5}"
state="$HOME/arm_gen_state"
here="$(dirname "$0")"
mkdir -p "$state" "$HOME/logs"

round=0
for episodes in $rounds; do
  for variant in 0 1 2 3 4 5 6 7 8 9; do
    seed=$((1000 * (round + 1) + variant))
    marker="$state/visit_${round}_$variant.done"
    if [ -e "$marker" ]; then
      continue
    fi
    if [ -e "$state/PAUSE" ]; then
      echo "paused"
      exit 0
    fi
    # Never let the buffer grow without bound while nothing is shipped.
    while [ "$(du -sm "$HOME/arm_buffer" | cut -f1)" -gt 3000 ]; do
      sleep 60
    done
    echo "$(date +%H:%M) round $round variant $variant episodes $episodes seed $seed"
    if bash "$here/run_visit.sh" "$variant" "$episodes" "$seed"; then
      touch "$marker"
    fi
  done
  round=$((round + 1))
done
echo "all rounds finished"
