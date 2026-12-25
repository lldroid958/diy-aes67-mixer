TOOLSET := sim
SHELL := /bin/bash
.SHELLFLAGS := -euo pipefail -c
.PHONY: all

all:
	mkdir -p build
	iverilog -g2012 -o build/tb_pcie_xdma_shim_reset.vvp \
	  fpga/rtl/pcie_xdma_shim.sv fpga/rtl/pcie_insert_wrapper.sv fpga/sim/tb_pcie_xdma_shim_reset.sv
	vvp build/tb_pcie_xdma_shim_reset.vvp | tee build/tb_pcie_xdma_shim_reset.log
	grep -q "TB_PCIE_XDMA_SHIM_RESET: PASS" build/tb_pcie_xdma_shim_reset.log
	PYTHONUNBUFFERED=1 COCOTB_RESULTS_FILE=build/results_pcie_xdma_shim.xml \
	$(MAKE) -f "$$(cocotb-config --makefiles)/Makefile.sim" \
	  SIM=verilator TOPLEVEL_LANG=verilog TOPLEVEL=pcie_xdma_shim \
	  VERILOG_SOURCES="$(CURDIR)/fpga/rtl/pcie_xdma_shim.sv" \
	  MODULE=test_pcie_xdma_shim PYTHONPATH="$(CURDIR)/fpga/sim" \
	  SIM_BUILD=build/sim_pcie_xdma_shim EXTRA_ARGS="-Wno-fatal -GN_CH=4"
	python3 fpga/sim/check_cocotb_xml.py build/results_pcie_xdma_shim.xml
