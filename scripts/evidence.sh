#!/usr/bin/env bash
# Run a command and save it as an evidence file: command, commit, date and tool
# versions first, then the unedited output. Exits with the command's status.
# Usage: scripts/evidence.sh results/phase-N/name.txt -- command args...
set -euo pipefail

out="$1"
shift
[[ "${1:-}" == "--" ]] && shift
mkdir -p "$(dirname "$out")"

{
  echo "command: $*"
  echo "commit: $(git rev-parse HEAD)$(git diff --quiet HEAD -- . ':!results' || echo ' (uncommitted changes)')"
  echo "date: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "tools: Python $(python3 -c 'import platform; print(platform.python_version())'), NumPy $(python3 -c 'import numpy; print(numpy.__version__)' 2>/dev/null || echo n/a), gz-sim $(gz sim --versions 2>/dev/null || echo n/a), ROS 2 ${ROS_DISTRO:-n/a}, renderer ${GALLIUM_DRIVER:-llvmpipe}"
  echo "---"
} > "$out"

set +e
"$@" 2>&1 | tee -a "$out"
status=${PIPESTATUS[0]}
set -e
echo "--- exit status $status" >> "$out"
exit "$status"
