# Settings shared by every module testbench. Include before Makefile.sim.
TB_COMMON := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
REPO := $(abspath $(TB_COMMON)/../..)
RTL := $(REPO)/rtl

SIM ?= verilator
TOPLEVEL_LANG = verilog
# Testbench builds only: harness code (file I/O, mixed blocking assignments in
# mantis_top_tb.sv) warns under -Wall. The RTL itself is held to a clean
# -Wall by scripts/lint.sh, which is the gate.
EXTRA_ARGS += --assert -Wno-fatal
export PYTHONPATH := $(TB_COMMON):$(REPO):$(PYTHONPATH)
