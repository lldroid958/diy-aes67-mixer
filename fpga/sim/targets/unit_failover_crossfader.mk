TOOLSET := iverilog
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_unit_failover_crossfader.vvp \
	  fpga/rtl/unit_failover_crossfader.sv fpga/sim/tb_unit_failover_crossfader.sv
	vvp build/tb_unit_failover_crossfader.vvp | tee build/tb_unit_failover_crossfader.log
	grep -q "TB_UNIT_FAILOVER_CROSSFADER: PASS" build/tb_unit_failover_crossfader.log
