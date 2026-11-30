# Run for both map shapes: `make K=8` (noise filter) and `make K=4` (region motion).
include ../common/common.mk

K ?= 8
export K

VERILOG_SOURCES = $(RTL)/common/mantis_pkg.sv $(RTL)/common/stream_reg.sv $(RTL)/pixel_age_map.sv
COCOTB_TOPLEVEL = pixel_age_map
COCOTB_TEST_MODULES = test_pixel_age_map
EXTRA_ARGS += -GK=$(K)
SIM_BUILD = sim_build/k$(K)
COCOTB_RESULTS_FILE = results_k$(K).xml

include $(shell cocotb-config --makefiles)/Makefile.sim
