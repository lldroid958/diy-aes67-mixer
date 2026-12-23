TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

M3A_SRCS := \
  $(CURDIR)/fpga/rtl/biquad_cascade_5band.sv \
  $(CURDIR)/fpga/rtl/compressor_core.sv \
  $(CURDIR)/fpga/rtl/tdm_crossbar_router.sv \
  $(CURDIR)/fpga/rtl/m3a_pilot_top.sv

all:
	mkdir -p build
	python3 fpga/sim/gen_comp_luts.py
	iverilog -g2012 -I fpga/rtl -o build/tb_m3a_reset.vvp \
	  fpga/rtl/biquad_cascade_5band.sv fpga/rtl/compressor_core.sv \
	  fpga/rtl/tdm_crossbar_router.sv fpga/rtl/m3a_pilot_top.sv \
	  fpga/sim/tb_m3a_reset.sv
	vvp build/tb_m3a_reset.vvp | tee build/tb_m3a_reset.log
	grep -q "TB_M3A_RESET: PASS" build/tb_m3a_reset.log
	COCOTB_RESULTS_FILE=build/results_m3a.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=m3a_pilot_top \
	  VERILOG_SOURCES="$(M3A_SRCS)" \
	  MODULE=test_tier1_m3a PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_m3a EXTRA_ARGS="+incdir+$(CURDIR)/fpga/rtl -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_m3a.xml
	COCOTB_RESULTS_FILE=build/results_m3a_96k.xml M3A_FS=96000 M3A_RAMP=192 \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=m3a_pilot_top \
	  VERILOG_SOURCES="$(M3A_SRCS)" \
	  MODULE=test_tier1_m3a PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_m3a_96k EXTRA_ARGS="+incdir+$(CURDIR)/fpga/rtl -GFS_HZ=96000 -GRAMP_SAMPLES=192 -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_m3a_96k.xml
	COCOTB_RESULTS_FILE=build/results_m3a_wd.xml M3A_RAMP=4 \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=m3a_pilot_top \
	  VERILOG_SOURCES="$(M3A_SRCS)" \
	  MODULE=test_tier1_m3a PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_m3a_wd EXTRA_ARGS="+incdir+$(CURDIR)/fpga/rtl -GRAMP_SAMPLES=4 -Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_m3a_wd.xml
