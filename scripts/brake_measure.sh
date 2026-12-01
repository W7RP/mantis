#!/usr/bin/env bash
# Braking distance and time across the dev speed range (R1, Phase 5): every
# speed with seeds 1, 2 and 3, one seed per parallel slot, then the table.
# Usage: scripts/brake_measure.sh OUT.jsonl   (after source scripts/sim_env.sh)
set -euo pipefail
cd "$(dirname "$0")/.."

out="$1"
rm -f "$out"
speeds=(1.5 2.0 2.5 3.0 3.5 4.0)
pids=()
for seed in 1 2 3; do
  python3 -m sim.brake_test --speeds "${speeds[@]}" --seeds "$seed" --slot "$seed" --json "$out" &
  pids+=("$!")
done
status=0
for pid in "${pids[@]}"; do
  wait "$pid" || status=1
done
python3 -m sim.brake_test --summarise "$out"
exit "$status"
