TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_channel_meter_reset.vvp \
	  fpga/rtl/channel_meter_and_hit_det.sv fpga/sim/tb_channel_meter_reset.sv
	vvp build/tb_channel_meter_reset.vvp | tee build/tb_channel_meter_reset.log
	grep -q "TB_CHANNEL_METER_RESET: PASS" build/tb_channel_meter_reset.log
	PYTHONUNBUFFERED=1 NUM_CHANNELS=4 HIT_CNT_W=16 REFRACTORY_SAMPLES=480 \
	COCOTB_RESULTS_FILE=build/results_channel_meter.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=icarus TOPLEVEL_LANG=verilog TOPLEVEL=channel_meter_and_hit_det \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/channel_meter_and_hit_det.sv" \
	  MODULE=test_channel_meter_and_hit_det PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_channel_meter \
	  COMPILE_ARGS="-g2012 -Pchannel_meter_and_hit_det.NUM_CHANNELS=4"
	python3 fpga/sim/check_cocotb_xml.py build/results_channel_meter.xml
	PYTHONUNBUFFERED=1 NUM_CHANNELS=4 HIT_CNT_W=8 REFRACTORY_SAMPLES=12 \
	COCOTB_RESULTS_FILE=build/results_channel_meter_fast.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=icarus TOPLEVEL_LANG=verilog TOPLEVEL=channel_meter_and_hit_det \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/channel_meter_and_hit_det.sv" \
	  MODULE=test_channel_meter_and_hit_det PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_channel_meter_fast \
	  COMPILE_ARGS="-g2012 -Pchannel_meter_and_hit_det.NUM_CHANNELS=4 -Pchannel_meter_and_hit_det.HIT_CNT_W=8 -Pchannel_meter_and_hit_det.REFRACTORY_SAMPLES=12"
	python3 fpga/sim/check_cocotb_xml.py build/results_channel_meter_fast.xml
