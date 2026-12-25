## fpga/constraints/nexys_video_gate_b1.xdc — part: xc7a200tsbg484-1 (GAP-04, ECO-001)
## Gate B1 = pattern RAM -> DUT (m3a_pilot_top) -> capture RAM over FT2232H UART.
## Top-level ports match fpga/rtl/gate_b1_m3a_wrapper.sv VERBATIM.
## Pinout & bank IOSTANDARDs cross-checked against Digilent Nexys-Video-Master.xdc:
##   - Bank 13 (VCCO = 2.5 V fixed): led[0..7] -> LVCMOS25
##   - Bank 14 (VCCO = 3.3 V fixed): uart_txd/uart_rxd -> LVCMOS33
##   - Bank 16 (VCCO = VADJ, 1.2 V default when SET_VADJ/VADJ_EN undriven): btnc, sw[0] -> LVCMOS12
##   - Bank 34 (VCCO = 3.3 V fixed): clk100 -> LVCMOS33
## NOTE: If a design ever drives SET_VADJ[1:0] away from 1.2 V, update rst_btn/sw[0] IOSTANDARD.

## Configuration bank & QSPI flash settings (Digilent Nexys Video S25FL256S)
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]

## 100 MHz system clock oscillator (Bank 34, 3.3 V)
set_property -dict { PACKAGE_PIN R4   IOSTANDARD LVCMOS33 } [get_ports { clk100 }]; #IO_L13P_T2_MRCC_34 Sch=sysclk
create_clock -name clk100 -period 10.000 -waveform {0.000 5.000} [get_ports { clk100 }]

## USB-UART bridge = FT2232H channel B (Bank 14, 3.3 V)
## Digilent schematic names are from the FPGA perspective:
##   uart_rx_out (AA19) = FPGA TX -> FTDI RX
##   uart_tx_in  (V18)  = FTDI TX -> FPGA RX (2-FF synced in gate_b1_uart_trx.sv)
set_property -dict { PACKAGE_PIN AA19 IOSTANDARD LVCMOS33 } [get_ports { uart_txd }]; #IO_L15P_T2_DQS_RDWR_B_14 Sch=uart_rx_out
set_property -dict { PACKAGE_PIN V18  IOSTANDARD LVCMOS33 } [get_ports { uart_rxd }]; #IO_L14P_T2_SRCC_14 Sch=uart_tx_in
set_false_path -to   [get_ports { uart_txd }]
set_false_path -from [get_ports { uart_rxd }]

## User LEDs[0..7] = heartbeat / UART activity / run / error / sat / sw status (Bank 13, 2.5 V)
set_property -dict { PACKAGE_PIN T14  IOSTANDARD LVCMOS25 } [get_ports { led[0] }]; #IO_L15P_T2_DQS_13 Sch=led[0]
set_property -dict { PACKAGE_PIN T15  IOSTANDARD LVCMOS25 } [get_ports { led[1] }]; #IO_L15N_T2_DQS_13 Sch=led[1]
set_property -dict { PACKAGE_PIN T16  IOSTANDARD LVCMOS25 } [get_ports { led[2] }]; #IO_L17P_T2_13 Sch=led[2]
set_property -dict { PACKAGE_PIN U16  IOSTANDARD LVCMOS25 } [get_ports { led[3] }]; #IO_L17N_T2_13 Sch=led[3]
set_property -dict { PACKAGE_PIN V15  IOSTANDARD LVCMOS25 } [get_ports { led[4] }]; #IO_L14N_T2_SRCC_13 Sch=led[4]
set_property -dict { PACKAGE_PIN W16  IOSTANDARD LVCMOS25 } [get_ports { led[5] }]; #IO_L16N_T2_13 Sch=led[5]
set_property -dict { PACKAGE_PIN W15  IOSTANDARD LVCMOS25 } [get_ports { led[6] }]; #IO_L16P_T2_13 Sch=led[6]
set_property -dict { PACKAGE_PIN Y13  IOSTANDARD LVCMOS25 } [get_ports { led[7] }]; #IO_L5P_T0_13 Sch=led[7]
set_false_path -to [get_ports { led[*] }]

## Center push button (BTNC, active-high) & slide switch SW0 (Bank 16, VADJ = 1.2 V default)
## Both inputs pass through 2-FF synchronizers (btn_sync, sw_sync) in gate_b1_m3a_wrapper.sv.
set_property -dict { PACKAGE_PIN B22  IOSTANDARD LVCMOS12 } [get_ports { rst_btn }]; #IO_L20N_T3_16 Sch=btnc
set_property -dict { PACKAGE_PIN E22  IOSTANDARD LVCMOS12 } [get_ports { sw[0] }];   #IO_L22P_T3_16 Sch=sw[0]
set_false_path -from [get_ports { rst_btn sw[*] }]
