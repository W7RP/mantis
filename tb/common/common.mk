# Settings shared by every module testbench. Include before Makefile.sim.
TB_COMMON := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
REPO := $(abspath $(TB_COMMON)/../..)
RTL := $(REPO)/rtl

SIM ?= verilator
TOPLEVEL_LANG = verilog
EXTRA_ARGS += --assert -Wno-fatal
export PYTHONPATH := $(TB_COMMON):$(REPO):$(PYTHONPATH)
