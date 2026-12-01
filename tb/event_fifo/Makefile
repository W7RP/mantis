# Run twice: `make` (32-bit counters) and `make CNT_W=4` (saturation).
include ../common/common.mk

DEPTH ?= 16
CNT_W ?= 32
export DEPTH CNT_W

VERILOG_SOURCES = $(RTL)/common/mantis_pkg.sv $(RTL)/common/sync_fifo.sv $(RTL)/event_fifo.sv
COCOTB_TOPLEVEL = event_fifo
COCOTB_TEST_MODULES = test_event_fifo
EXTRA_ARGS += -GDEPTH=$(DEPTH) -GCNT_W=$(CNT_W)
SIM_BUILD = sim_build/d$(DEPTH)_c$(CNT_W)
COCOTB_RESULTS_FILE = results_d$(DEPTH)_c$(CNT_W).xml

include $(shell cocotb-config --makefiles)/Makefile.sim
