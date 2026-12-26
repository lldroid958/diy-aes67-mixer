TOOLSET := iverilog
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	python3 -m unittest fpga/golden/pdc_delay_ping/test_tier2_pdc_delay_ping.py
	iverilog -g2012 -Wall -o build/tb_pdc_delay_and_ping.vvp \
	  fpga/rtl/pdc_delay_and_ping.sv fpga/sim/tb_pdc_delay_and_ping.sv
	vvp build/tb_pdc_delay_and_ping.vvp | tee build/tb_pdc_delay_and_ping.log
	grep -q "TB_PDC_DELAY_AND_PING: PASS" build/tb_pdc_delay_and_ping.log
	python3 fpga/sim/test_tier1_pdc_delay_ping.py | tee build/test_tier1_pdc_delay_ping.log
	grep -q "TEST_TIER1_PDC_DELAY_PING: PASS" build/test_tier1_pdc_delay_ping.log
