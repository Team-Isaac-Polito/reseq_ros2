#!/usr/bin/env bash
# Stop the model servers started by serve_lap.sh and serve_vlm.sh on this node.
for pidfile in "$HOME"/arm_zero_shot/run/*/pid; do
  [ -f "$pidfile" ] || continue
  pid="$(cat "$pidfile")"
  if kill -0 "$pid" 2>/dev/null; then
    kill "$pid" && echo "stopped $pid ($pidfile)"
  fi
done
