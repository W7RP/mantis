#!/usr/bin/env bash
# Builds the pinned event camera plugin with our patch into build/event_plugin/install.
set -euo pipefail

repo_root="$(cd "$(dirname "$0")/.." && pwd)"
upstream="$repo_root/sim/third_party/gz_event_camera_plugin"
pinned_commit="2652ef36415041efdf8ea85ebc457ad9ec781cb9"
ws="$repo_root/build/event_plugin"

if [[ ! -d "$upstream/ec_jazzy" ]]; then
  echo "plugin source missing; run: git submodule update --init" >&2
  exit 1
fi
actual_commit="$(git -C "$upstream" rev-parse HEAD)"
if [[ "$actual_commit" != "$pinned_commit" ]]; then
  echo "plugin is at $actual_commit, expected $pinned_commit" >&2
  exit 1
fi

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

rm -rf "$ws/src"
mkdir -p "$ws/src"
cp -r "$upstream/ec_jazzy" "$ws/src/event_camera_plugin"
patch -d "$ws/src/event_camera_plugin" -p2 --forward --quiet \
  < "$repo_root/sim/patches/event_camera_plugin_empty_batches.patch"

cd "$ws"
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "built plugin $pinned_commit (patched) in $ws/install"
