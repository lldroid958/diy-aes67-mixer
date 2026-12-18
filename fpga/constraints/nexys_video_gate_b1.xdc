## fpga/constraints/nexys_video_gate_b1.xdc — part: xc7a200t-sbg484-1 (GAP-04, ECO-001)
## Gate B1 = pattern RAM -> DUT -> capture RAM. NO audio/eth pins needed.
## Cross-check against Digilent's master Nexys Video XDC before first Vivado build.

set_property CFGBVS VCCO        [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]

create_clock -name clk100 -period 10.000 [get_ports clk100]
set_property -dict {PACKAGE_PIN R4  IOSTANDARD LVCMOS33} [get_ports clk100]

# UART = FT2232H channel B (capture/trigger path)
set_property -dict {PACKAGE_PIN AA19 IOSTANDARD LVCMOS33} [get_ports uart_txd]
set_property -dict {PACKAGE_PIN V18  IOSTANDARD LVCMOS33} [get_ports uart_rxd]
set_false_path -to   [get_ports uart_txd]
set_false_path -from [get_ports uart_rxd]

# LEDs[0..7] = pass/fail/heartbeat
set_property -dict {PACKAGE_PIN T14 IOSTANDARD LVCMOS25} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN T15 IOSTANDARD LVCMOS25} [get_ports {led[1]}]
set_property -dict {PACKAGE_PIN T16 IOSTANDARD LVCMOS25} [get_ports {led[2]}]
set_property -dict {PACKAGE_PIN U16 IOSTANDARD LVCMOS25} [get_ports {led[3]}]
set_property -dict {PACKAGE_PIN V15 IOSTANDARD LVCMOS25} [get_ports {led[4]}]
set_property -dict {PACKAGE_PIN W16 IOSTANDARD LVCMOS25} [get_ports {led[5]}]
set_property -dict {PACKAGE_PIN W15 IOSTANDARD LVCMOS25} [get_ports {led[6]}]
set_property -dict {PACKAGE_PIN Y13 IOSTANDARD LVCMOS25} [get_ports {led[7]}]

# Reset button (btn0), switches for vector-set select
set_property -dict {PACKAGE_PIN B22 IOSTANDARD LVCMOS25} [get_ports rst_btn]
set_property -dict {PACKAGE_PIN E22 IOSTANDARD LVCMOS25} [get_ports {sw[0]}]
set_false_path -from [get_ports {rst_btn sw[*]}]
