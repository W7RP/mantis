#!/usr/bin/env bash
# Builds the lockstep bridge (sim/bridge) with the verilated mantis_top into
# build/bridge/install, and runs its unit tests. Needs the event plugin built
# first (scripts/build_event_plugin.sh), for its message types.
set -euo pipefail

repo_root="$(cd "$(dirname "$0")/.." && pwd)"
ws="$repo_root/build/bridge"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$repo_root/build/event_plugin/install/setup.bash"
set -u

mkdir -p "$ws"
cd "$ws"
colcon build --base-paths "$repo_root/sim/bridge" --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --base-paths "$repo_root/sim/bridge" --ctest-args --output-on-failure
colcon test-result --verbose
echo "built mantis_bridge in $ws/install"
