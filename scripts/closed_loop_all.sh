#!/usr/bin/env bash
# Fly every seed of the given dev configs in closed loop, SLOTS runs at a
# time, each in its own slot (ROS domain). Runs that already exist are kept.
# Usage: SLOTS=4 scripts/closed_loop_all.sh rtl|baseline CONFIG...
#        (after source scripts/sim_env.sh)
set -euo pipefail
cd "$(dirname "$0")/.."

detector="$1"
shift
slots="${SLOTS:-4}"
jobs=()
for config in "$@"; do
  [[ "$config" == *held-out* ]] && { echo "refusing held-out config $config" >&2; exit 1; }
  id="$(basename "$config" .toml)"
  for seed in $(python3 -c "import sys; from sim.scenario_config import load; from pathlib import Path; print(*load(Path(sys.argv[1])).seeds)" "$config"); do
    [[ -f "sim/runs/$detector/${id}_${seed}/meta.json" ]] && continue
    rm -rf "sim/runs/$detector/${id}_${seed}"
    jobs+=("$config $seed")
  done
done
echo "${#jobs[@]} runs to fly with $slots slots"

run_slot() {
  local slot="$1"
  shift
  local status=0
  while read -r config seed; do
    python3 -m sim.closed_loop "$config" --seed "$seed" --detector "$detector" --slot "$slot" || status=1
  done
  return "$status"
}

pids=()
for ((k = 0; k < slots; k++)); do
  printf '%s\n' "${jobs[@]}" | awk -v k="$k" -v n="$slots" 'NF && (NR - 1) % n == k' | run_slot "$((k + 1))" &
  pids+=("$!")
done
status=0
for pid in "${pids[@]}"; do
  wait "$pid" || status=1
done
exit "$status"
