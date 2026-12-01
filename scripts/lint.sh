#!/usr/bin/env bash
# Lint the RTL with Verilator: the whole design under mantis_top, then every
# module as its own top. Exits non-zero on any warning.
# Usage: scripts/lint.sh
set -euo pipefail
cd "$(dirname "$0")/.."

pkg=rtl/common/mantis_pkg.sv
mapfile -t files < <(find rtl -name '*.sv' ! -path "$pkg" | sort)
status=0

if [[ -f rtl/mantis_top.sv ]]; then
  echo "== mantis_top (whole design)"
  if verilator --lint-only -Wall --top-module mantis_top "$pkg" "${files[@]}"; then
    echo "clean"
  else
    status=1
  fi
fi

# With one module as top, the package parameters meant for the other modules
# look unused, so UNUSEDPARAM is off here only. Every module except the Phase 0
# smoke counter sits under mantis_top, whose lint above keeps the rule on.
for f in "${files[@]}"; do
  top=$(basename "$f" .sv)
  echo "== $top"
  if verilator --lint-only -Wall -Wno-UNUSEDPARAM --top-module "$top" "$pkg" "${files[@]}"; then
    echo "clean"
  else
    status=1
  fi
done
exit "$status"
