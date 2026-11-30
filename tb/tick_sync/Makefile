# Run twice: `make` and `make DELAY=1` (an extra register slice on the event path).
include ../common/common.mk

DELAY ?= 0

VERILOG_SOURCES = $(RTL)/common/mantis_pkg.sv $(RTL)/common/sync_fifo.sv $(RTL)/common/stream_reg.sv \
                  $(RTL)/event_fifo.sv $(RTL)/tick_sync.sv $(CURDIR)/tick_sync_tb.sv
COCOTB_TOPLEVEL = tick_sync_tb
COCOTB_TEST_MODULES = test_tick_sync
EXTRA_ARGS += -GEXTRA_EVENT_DELAY=$(DELAY)
SIM_BUILD = sim_build/delay$(DELAY)
COCOTB_RESULTS_FILE = results_delay$(DELAY).xml

include $(shell cocotb-config --makefiles)/Makefile.sim
