TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_eth_switch_3port_ptp_reset.vvp \
	  fpga/rtl/ptp_hw_timestamper.sv fpga/rtl/eth_switch_3port_ptp.sv \
	  fpga/sim/tb_eth_switch_3port_ptp_reset.sv
	vvp build/tb_eth_switch_3port_ptp_reset.vvp | tee build/tb_eth_switch_3port_ptp_reset.log
	grep -q "TB_ETH_SWITCH_3PORT_PTP_RESET: PASS" build/tb_eth_switch_3port_ptp_reset.log
	PYTHONUNBUFFERED=1 SW_MAX_FRAME_BYTES=256 SW_MIN_FRAME_BYTES=14 SW_FDB_ENTRIES=4 SW_CNT_W=16 SW_FULL_MTU=0 \
	COCOTB_RESULTS_FILE=build/results_eth_switch_3port_ptp_compact.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=icarus TOPLEVEL_LANG=verilog TOPLEVEL=eth_switch_3port_ptp \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/ptp_hw_timestamper.sv $(CURDIR)/fpga/rtl/eth_switch_3port_ptp.sv" \
	  MODULE=test_eth_switch_3port_ptp PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_eth_switch_3port_ptp_compact \
	  COMPILE_ARGS="-g2012 -Peth_switch_3port_ptp.MAX_FRAME_BYTES=256 -Peth_switch_3port_ptp.MIN_FRAME_BYTES=14 -Peth_switch_3port_ptp.FDB_ENTRIES=4 -Peth_switch_3port_ptp.CNT_W=16"
	python3 fpga/sim/check_cocotb_xml.py build/results_eth_switch_3port_ptp_compact.xml
	PYTHONUNBUFFERED=1 SW_MAX_FRAME_BYTES=1522 SW_MIN_FRAME_BYTES=60 SW_FDB_ENTRIES=8 SW_CNT_W=16 SW_FULL_MTU=1 \
	COCOTB_RESULTS_FILE=build/results_eth_switch_3port_ptp_mtu.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=icarus TOPLEVEL_LANG=verilog TOPLEVEL=eth_switch_3port_ptp \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/ptp_hw_timestamper.sv $(CURDIR)/fpga/rtl/eth_switch_3port_ptp.sv" \
	  MODULE=test_eth_switch_3port_ptp PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_eth_switch_3port_ptp_mtu \
	  COMPILE_ARGS="-g2012 -Peth_switch_3port_ptp.MAX_FRAME_BYTES=1522 -Peth_switch_3port_ptp.MIN_FRAME_BYTES=60 -Peth_switch_3port_ptp.FDB_ENTRIES=8 -Peth_switch_3port_ptp.CNT_W=16"
	python3 fpga/sim/check_cocotb_xml.py build/results_eth_switch_3port_ptp_mtu.xml
