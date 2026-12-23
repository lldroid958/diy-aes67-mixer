TOOLSET := iverilog
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_ptp_vcxo_servo.vvp \
	  fpga/rtl/ptp_vcxo_pi_servo.sv fpga/sim/tb_ptp_vcxo_servo.sv
	vvp build/tb_ptp_vcxo_servo.vvp | tee build/tb_ptp_vcxo_servo.log
	grep -q "TB_PTP_VCXO_SERVO: PASS" build/tb_ptp_vcxo_servo.log
