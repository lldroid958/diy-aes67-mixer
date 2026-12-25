TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_pcie_insert_reset.vvp \
	  fpga/rtl/pcie_insert_wrapper.sv fpga/sim/tb_pcie_insert_reset.sv
	vvp build/tb_pcie_insert_reset.vvp | tee build/tb_pcie_insert_reset.log
	grep -q "TB_PCIE_INSERT_RESET: PASS" build/tb_pcie_insert_reset.log
	iverilog -g2012 -Ptb_pcie_insert_reset.NC1=1 -o build/tb_pcie_insert_one.vvp \
	  fpga/rtl/pcie_insert_wrapper.sv fpga/sim/tb_pcie_insert_reset.sv
	vvp build/tb_pcie_insert_one.vvp | tee build/tb_pcie_insert_one.log
	grep -q "TB_PCIE_INSERT_RESET: PASS" build/tb_pcie_insert_one.log
	PYTHONUNBUFFERED=1 COCOTB_RESULTS_FILE=build/results_pcie.xml PCIE_N_CH=32 PCIE_FS=48000 \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=pcie_insert_wrapper \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/pcie_insert_wrapper.sv" \
	  MODULE=test_tier1_pcie_insert PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_pcie EXTRA_ARGS="-Wno-fatal"
	python3 fpga/sim/check_cocotb_xml.py build/results_pcie.xml
