#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p .local/fleet-sim
run=$(mktemp -d "$PWD/.local/fleet-sim/office.XXXXXXXX")
echo "Office: $run"
docker build --iidfile "$run/image.id" tools/fleet_sim >"$run/build.log" 2>&1 || {
    tail -35 "$run/build.log" >&2
    exit 1
}
exec docker run --rm --init --pull never --network none --read-only --tmpfs /tmp:rw,exec \
    --user "$(id -u):$(id -g)" --cap-drop ALL --security-opt no-new-privileges \
    --mount "type=bind,src=$run,dst=/output" "$(cat "$run/image.id")"
