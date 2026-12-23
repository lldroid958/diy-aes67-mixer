TOOLSET := iverilog
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_tdm8_i2s_framer.vvp \
	  fpga/rtl/tdm8_i2s_framer.sv fpga/sim/tb_tdm8_i2s_framer.sv
	vvp build/tb_tdm8_i2s_framer.vvp | tee build/tb_tdm8_i2s_framer.log
	grep -q "TB_TDM8_I2S_FRAMER: PASS" build/tb_tdm8_i2s_framer.log
