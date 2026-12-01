#!/usr/bin/env bash
# Braking distance and time across the dev speed range (R1, Phase 5): every
# speed with seeds 1, 2 and 3, then the table. Runs one at a time; a first
# attempt with three Gazebo instances in parallel lost two of them.
# Usage: scripts/brake_measure.sh OUT.jsonl   (after source scripts/sim_env.sh)
set -euo pipefail
cd "$(dirname "$0")/.."

out="$1"
rm -f "$out"
python3 -m sim.brake_test --speeds 1.5 2.0 2.5 3.0 3.5 4.0 --seeds 1 2 3 --json "$out"
python3 -m sim.brake_test --summarise "$out"
