#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
mode=${1:-normal}
extra=()
case "$mode" in
  normal|drop-a)
    mkdir -p .local/arm-cell
    out=$(mktemp -d "$PWD/.local/arm-cell/run.XXXXXXXX")
    echo "$out" ;;
  assigned)
    [[ $# == 5 && $2 =~ ^[0-9a-f]{32}$ && $3 =~ ^arm_[ab]$ && $4 =~ ^[1-9][0-9]*$ ]]
    out=$5
    [[ "$out" == /*/operation-"$2" ]]
    mkdir -m 700 "$out"
    extra=(-i --name "mb-cell-$2" -e "CELL_JOB=$2" -e "CELL_ARM=$3" -e "CELL_GENERATION=$4") ;;
  *) echo '사용법: bash tools/arm_cell/run.sh [normal|drop-a]' >&2; exit 2 ;;
esac
image=$(docker image inspect --format '{{.Id}}' motionbrain-visual-tools:jazzy)
echo "$image" > "$out/image.id"
exec docker run ${extra[@]+"${extra[@]}"} --rm --init --pull never --network none --read-only --tmpfs /tmp:rw,exec \
  --cap-drop ALL --security-opt no-new-privileges --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e GZ_IP=127.0.0.1 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e PYTHONPATH=/work -e PYTHONDONTWRITEBYTECODE=1 \
  --mount "type=bind,src=$out,dst=/output" \
  --mount "type=bind,src=$PWD/tools/arm_cell,dst=/work/tools/arm_cell,readonly" \
  --mount "type=bind,src=$PWD/tools/visualization/display-pose.json,dst=/work/tools/visualization/display-pose.json,readonly" \
  --mount "type=bind,src=$PWD/learning/robot_visualization.py,dst=/work/learning/robot_visualization.py,readonly" \
  --mount "type=bind,src=$PWD/ros2_ws/src/motionbrain_description/urdf/motionbrain.urdf,dst=/work/arm.urdf,readonly" \
  --entrypoint bash "$image" -ec 'source /opt/ros/jazzy/setup.bash; exec timeout -k 8 60 python3 -u /work/tools/arm_cell/sim.py "$1"' arm-cell "${1:-normal}"
