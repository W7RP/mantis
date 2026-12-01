include ../common/common.mk

VERILOG_SOURCES = $(RTL)/common/mantis_pkg.sv $(RTL)/looming_detect.sv
COCOTB_TOPLEVEL = looming_detect
COCOTB_TEST_MODULES = test_looming_detect

include $(shell cocotb-config --makefiles)/Makefile.sim
