TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_aes67_rtp_l24_reset.vvp \
	  fpga/rtl/aes67_rtp_l24_engine.sv fpga/sim/tb_aes67_rtp_l24_reset.sv
	vvp build/tb_aes67_rtp_l24_reset.vvp | tee build/tb_aes67_rtp_l24_reset.log
	grep -q "TB_AES67_RTP_L24_RESET: PASS" build/tb_aes67_rtp_l24_reset.log
	PYTHONUNBUFFERED=1 AES67_N_CH=4 AES67_SPP=4 AES67_JB_SLOTS=4 AES67_CNT_W=16 AES67_FULL_SCALE=0 \
	COCOTB_RESULTS_FILE=build/results_aes67_rtp_l24_compact.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=icarus TOPLEVEL_LANG=verilog TOPLEVEL=aes67_rtp_l24_engine \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/aes67_rtp_l24_engine.sv" \
	  MODULE=test_aes67_rtp_l24_engine PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_aes67_rtp_l24_compact \
	  COMPILE_ARGS="-g2012 -Paes67_rtp_l24_engine.N_CH=4 -Paes67_rtp_l24_engine.SPP=4 -Paes67_rtp_l24_engine.JB_SLOTS=4 -Paes67_rtp_l24_engine.CNT_W=16"
	python3 fpga/sim/check_cocotb_xml.py build/results_aes67_rtp_l24_compact.xml
	PYTHONUNBUFFERED=1 AES67_N_CH=8 AES67_SPP=48 AES67_JB_SLOTS=8 AES67_CNT_W=16 AES67_FULL_SCALE=1 \
	COCOTB_RESULTS_FILE=build/results_aes67_rtp_l24_8x48.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=icarus TOPLEVEL_LANG=verilog TOPLEVEL=aes67_rtp_l24_engine \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/aes67_rtp_l24_engine.sv" \
	  MODULE=test_aes67_rtp_l24_engine PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_aes67_rtp_l24_8x48 \
	  COMPILE_ARGS="-g2012 -Paes67_rtp_l24_engine.N_CH=8 -Paes67_rtp_l24_engine.SPP=48 -Paes67_rtp_l24_engine.JB_SLOTS=8 -Paes67_rtp_l24_engine.CNT_W=16"
	python3 fpga/sim/check_cocotb_xml.py build/results_aes67_rtp_l24_8x48.xml
