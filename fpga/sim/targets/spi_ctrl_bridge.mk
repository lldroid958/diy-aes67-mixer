TOOLSET := iverilog
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_spi_ctrl_bridge.vvp \
	  fpga/rtl/atomic_ctrl_regbank.sv fpga/rtl/spi_ctrl_bridge.sv \
	  fpga/sim/tb_spi_ctrl_bridge.sv
	vvp build/tb_spi_ctrl_bridge.vvp | tee build/tb_spi_ctrl_bridge.log
	grep -q "TB_SPI_CTRL_BRIDGE: PASS" build/tb_spi_ctrl_bridge.log
