TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	PYTHONUNBUFFERED=1 COCOTB_RESULTS_FILE=build/results_crossbar_wd_b.xml CROSSBAR_RAMP=4 \
	TESTCASE=test_silence_dc_idle,test_gained_sparse_random,test_overdrive_saturation,test_atomic_mid_block_commit,test_multi_commit_sequence,test_crossfade_dc_swap_steps,test_watchdog_ramp,test_backpressure_integrity,test_reset_midstream,test_input_clamp,test_hard_mute \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=tdm_crossbar_router \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/tdm_crossbar_router.sv" \
	  MODULE=test_tier1_crossbar PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_crossbar_wd_b EXTRA_ARGS="-GRAMP_SAMPLES=4 -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_crossbar_wd_b.xml
