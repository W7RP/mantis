SIM ?= verilator
TOPLEVEL_LANG = verilog
VERILOG_SOURCES = $(CURDIR)/../../rtl/smoke/smoke_counter.sv
COCOTB_TOPLEVEL = smoke_counter
COCOTB_TEST_MODULES = test_smoke

include $(shell cocotb-config --makefiles)/Makefile.sim
