# Needs the Phase 2 dev recordings under sim/recordings/ and the ROS 2
# environment (source scripts/sim_env.sh) to read them.
include ../common/common.mk

STIM_DIR := $(REPO)/build/tb_mantis_top
export STIM_DIR
$(shell mkdir -p $(STIM_DIR))

VERILOG_SOURCES = $(RTL)/common/mantis_pkg.sv $(RTL)/common/sync_fifo.sv $(RTL)/event_fifo.sv \
                  $(RTL)/tick_sync.sv $(RTL)/common/stream_reg.sv $(RTL)/pixel_age_map.sv $(RTL)/noise_filter.sv $(RTL)/ego_comp.sv \
                  $(RTL)/region_motion.sv $(RTL)/looming_detect.sv $(RTL)/control_fsm.sv $(RTL)/mantis_top.sv \
                  $(CURDIR)/mantis_top_tb.sv
COCOTB_TOPLEVEL = mantis_top_tb
COCOTB_TEST_MODULES = test_mantis_top
EXTRA_ARGS += -O3 --timing
PLUSARGS += +stimdir=$(STIM_DIR)

include $(shell cocotb-config --makefiles)/Makefile.sim
