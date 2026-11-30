#!/usr/bin/env bash
# Record every seed of every dev and calibration scenario into sim/recordings/.
# Runs that already have a meta.json are kept; failed runs are listed at the end.
# Usage: scripts/record_all.sh [max seeds per config]
set -euo pipefail

cd "$(dirname "$0")/.."
# shellcheck disable=SC1091
source scripts/sim_env.sh
max_seeds="${1:-0}"

mkdir -p build
exec 9> build/record_all.lock
if ! flock -n 9; then
  echo "record_all.sh is already running" >&2
  exit 1
fi

failed=()
while read -r config seed; do
  id="$(basename "$config" .toml)"
  dir="sim/recordings/${id}_${seed}"
  if [[ -f "$dir/meta.json" ]]; then
    continue
  fi
  rm -rf "$dir"
  if ! python3 -m sim.record "$config" --seed "$seed"; then
    failed+=("$config $seed")
  fi
done < <(python3 - "$max_seeds" <<'EOF'
import sys
from pathlib import Path
from sim.scenario_config import load
limit = int(sys.argv[1])
for directory in ("sim/scenarios/calib", "sim/scenarios/dev"):
    for path in sorted(Path(directory).glob("*.toml")):
        seeds = load(path).seeds
        for seed in seeds[:limit] if limit > 0 else seeds:
            print(path, seed)
EOF
)

if (( ${#failed[@]} )); then
  printf 'FAILED %s\n' "${failed[@]}"
  exit 1
fi
echo "all recordings present"
