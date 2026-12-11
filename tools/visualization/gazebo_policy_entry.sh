#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="/workspace:${PYTHONPATH:-}"
server_logs=$(mktemp -d /output/server.XXXXXX)
export MOTIONBRAIN_GAZEBO_SERVER_LOGS="$server_logs"
Xvfb "$DISPLAY" -screen 0 640x480x24 >"$server_logs/xvfb.log" 2>&1 &
x_pid=$!
gz sim -s -v 3 /output/world.sdf >"$server_logs/server.log" 2>&1 &
gz_pid=$!
trap 'kill "$gz_pid" "$x_pid" 2>/dev/null || true; wait || true' EXIT INT TERM
python3 /workspace/tools/run_gazebo_policy.py "$@"
