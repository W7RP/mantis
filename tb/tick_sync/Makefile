include ../common/common.mk

VERILOG_SOURCES = $(RTL)/common/mantis_pkg.sv $(RTL)/common/sync_fifo.sv $(RTL)/event_fifo.sv \
                  $(RTL)/tick_sync.sv $(CURDIR)/tick_sync_tb.sv
COCOTB_TOPLEVEL = tick_sync_tb
COCOTB_TEST_MODULES = test_tick_sync

include $(shell cocotb-config --makefiles)/Makefile.sim
