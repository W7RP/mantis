include ../common/common.mk

VERILOG_SOURCES = $(RTL)/common/mantis_pkg.sv $(RTL)/ego_comp.sv
COCOTB_TOPLEVEL = ego_comp
COCOTB_TEST_MODULES = test_ego_comp

include $(shell cocotb-config --makefiles)/Makefile.sim
