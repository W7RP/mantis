#!/usr/bin/env bash
# Run inside WSL (Ubuntu 24.04) from any folder.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"

sudo apt-get update
sudo apt-get install -y ghdl make g++ git python3-venv \
  autoconf flex bison help2man perl libfl2 libfl-dev zlib1g-dev

# Ubuntu 24.04 packages Verilator 5.020, but cocotb 2.1 needs 5.036 or later,
# so build it from source (this takes a while).
want=5.036
if ! verilator --version 2>/dev/null | grep -q "Verilator $want"; then
  src="$(mktemp -d)"
  trap 'rm -rf "$src"' EXIT
  # Cap parallel jobs: a full-width Verilator build can exhaust the WSL2 memory limit
  jobs="$(nproc)"
  if [ "$jobs" -gt 4 ]; then jobs=4; fi
  git clone --depth 1 --branch "v$want" https://github.com/verilator/verilator.git "$src"
  (cd "$src" && autoconf && ./configure && make -j"$jobs" && sudo make install)
  hash -r
fi

# system-site-packages lets this environment also see ROS 2 Python packages
python3 -m venv --system-site-packages "$root/.venv"
"$root/.venv/bin/pip" install -r "$root/requirements.txt"

echo "Done. Next: source .venv/bin/activate && make -C tb/smoke"
