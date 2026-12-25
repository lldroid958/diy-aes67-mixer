TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

M3A_SYS_SRCS := \
  $(CURDIR)/fpga/rtl/biquad_cascade_5band.sv \
  $(CURDIR)/fpga/rtl/compressor_core.sv \
  $(CURDIR)/fpga/rtl/tdm_crossbar_router.sv \
  $(CURDIR)/fpga/rtl/m3a_pilot_top.sv \
  $(CURDIR)/fpga/rtl/tdm8_i2s_framer.sv \
  $(CURDIR)/fpga/rtl/atomic_ctrl_regbank.sv \
  $(CURDIR)/fpga/rtl/unit_failover_crossfader.sv \
  $(CURDIR)/fpga/rtl/m3a_system_top.sv

all:
	mkdir -p build
	python3 fpga/sim/gen_comp_luts.py
	iverilog -g2012 -I fpga/rtl -o build/tb_m3a_system_reset.vvp \
	  fpga/rtl/biquad_cascade_5band.sv \
	  fpga/rtl/compressor_core.sv \
	  fpga/rtl/tdm_crossbar_router.sv fpga/rtl/m3a_pilot_top.sv \
	  fpga/rtl/tdm8_i2s_framer.sv fpga/rtl/atomic_ctrl_regbank.sv \
	  fpga/rtl/unit_failover_crossfader.sv fpga/rtl/m3a_system_top.sv \
	  fpga/sim/tb_m3a_system_reset.sv
	vvp build/tb_m3a_system_reset.vvp | tee build/tb_m3a_system_reset.log
	grep -q "TB_M3A_SYSTEM_RESET: PASS" build/tb_m3a_system_reset.log
	COCOTB_RESULTS_FILE=build/results_m3a_system.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=m3a_system_top \
	  VERILOG_SOURCES="$(M3A_SYS_SRCS)" \
	  MODULE=test_m3a_system_top PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_m3a_system \
	  EXTRA_ARGS="+incdir+$(CURDIR)/fpga/rtl -Wno-fatal -GCLK_PER_BCLK=2 -GHB_TIMEOUT_CYCLES=64"
	python3 fpga/sim/check_cocotb_xml.py build/results_m3a_system.xml
