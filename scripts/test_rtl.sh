#!/usr/bin/env bash
# Run every cocotb testbench, in every parameter set it needs, and list the
# results. Exits non-zero if any run fails. The mantis_top tests need the dev
# recordings and the ROS 2 environment: source scripts/sim_env.sh first.
# Usage: scripts/test_rtl.sh [tb ...]   (default: all)
set -euo pipefail
cd "$(dirname "$0")/.."

runs=(
  "smoke"
  "event_fifo"
  "event_fifo CNT_W=4"
  "tick_sync"
  "tick_sync DELAY=1"
  "pixel_age_map K=8"
  "pixel_age_map K=4"
  "noise_filter"
  "ego_comp"
  "region_motion"
  "looming_detect"
  "control_fsm"
  "control_fsm TIMEOUT=1000"
  "mantis_top"
)
if [[ $# -gt 0 ]]; then
  wanted=" $* "
  selected=()
  for r in "${runs[@]}"; do
    [[ "$wanted" == *" ${r%% *} "* ]] && selected+=("$r")
  done
  runs=("${selected[@]}")
fi

status=0
summary=()
for r in "${runs[@]}"; do
  read -r tb args <<< "$r"
  echo "===== make -C tb/$tb ${args:-}"
  # shellcheck disable=SC2086
  if make -C "tb/$tb" ${args:-}; then
    summary+=("PASS  tb/$tb ${args:-}")
  else
    summary+=("FAIL  tb/$tb ${args:-}")
    status=1
  fi
done
echo "===== summary"
printf '%s\n' "${summary[@]}"
exit "$status"
