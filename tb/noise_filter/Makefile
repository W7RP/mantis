include ../common/common.mk

VERILOG_SOURCES = $(RTL)/common/mantis_pkg.sv $(RTL)/common/stream_reg.sv $(RTL)/pixel_age_map.sv $(RTL)/noise_filter.sv
COCOTB_TOPLEVEL = noise_filter
COCOTB_TEST_MODULES = test_noise_filter

include $(shell cocotb-config --makefiles)/Makefile.sim
