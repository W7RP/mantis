# Run twice: `make` (the real 999,000-cycle timeout, for the R9 tests) and
# `make TIMEOUT=1000` (the random comparison with a reference, which needs
# many timeouts in a short run).
include ../common/common.mk

TIMEOUT ?= 999000
export TIMEOUT

VERILOG_SOURCES = $(RTL)/common/mantis_pkg.sv $(RTL)/control_fsm.sv
COCOTB_TOPLEVEL = control_fsm
COCOTB_TEST_MODULES = test_control_fsm
EXTRA_ARGS += -GTIMEOUT_CYCLES=$(TIMEOUT)
SIM_BUILD = sim_build/t$(TIMEOUT)
COCOTB_RESULTS_FILE = results_t$(TIMEOUT).xml

include $(shell cocotb-config --makefiles)/Makefile.sim
