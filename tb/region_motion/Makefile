include ../common/common.mk

VERILOG_SOURCES = $(RTL)/common/mantis_pkg.sv $(RTL)/common/stream_reg.sv $(RTL)/pixel_age_map.sv $(RTL)/region_motion.sv
COCOTB_TOPLEVEL = region_motion
COCOTB_TEST_MODULES = test_region_motion

include $(shell cocotb-config --makefiles)/Makefile.sim
