## fpga/constraints/nexys_video_i2s2_rgmii.xdc — part: xc7a200tsbg484-1 (GAP-04, ECO-001)
## M1/M2 & Gate B2 Nexys Video bring-up constraints:
##   - 100 MHz system clock, FT2232H UART, LEDs[0..7], BTNC/SW0
##   - Digilent Pmod I2S2 on Header JB (primary, 0-ohm shunts for >=10 MHz MCLK)
##     with Header JA (200-ohm series resistors, <10 MHz caveat) documented below
##   - Onboard Realtek RTL8211E-VL 10/100/1000BASE-T RGMII PHY (Bank 13 @ 2.5 V, reset Bank 34 @ 3.3 V)
## Cross-checked against Digilent Nexys-Video-Master.xdc & Pmod I2S2 Reference Manual.
##
## NOTE: Pair this XDC with the M1/M2 / Gate B2 board top-level wrapper exposing these ports.
##       For RGMII bring-up (docs/12 Sec.2): enable PHY internal 2 ns TX/RX delay straps
##       (RGMII-ID), forward TXC via ODDR, and capture RXD/RXCTL via IDELAYE2 + 200 MHz IDELAYCTRL.
## NOTE: Optional active-low CPU_RESETN lives at PACKAGE_PIN G4 (LVCMOS15, Bank 35 DDR3 1.5 V);
##       BTNC (B22, active-high, LVCMOS12, Bank 16 VADJ=1.2 V default) is kept active to match Gate B1.

## Configuration bank & QSPI flash settings (Digilent Nexys Video S25FL256S)
set_property CFGBVS VCCO [current_design]
set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]

## 100 MHz system clock oscillator (Bank 34, 3.3 V)
set_property -dict { PACKAGE_PIN R4   IOSTANDARD LVCMOS33 } [get_ports { clk100 }]; #IO_L13P_T2_MRCC_34 Sch=sysclk
create_clock -name clk100 -period 10.000 -waveform {0.000 5.000} [get_ports { clk100 }]

## USB-UART bridge = FT2232H channel B (Bank 14, 3.3 V)
set_property -dict { PACKAGE_PIN AA19 IOSTANDARD LVCMOS33 } [get_ports { uart_txd }]; #IO_L15P_T2_DQS_RDWR_B_14 Sch=uart_rx_out
set_property -dict { PACKAGE_PIN V18  IOSTANDARD LVCMOS33 } [get_ports { uart_rxd }]; #IO_L14P_T2_SRCC_14 Sch=uart_tx_in
set_false_path -to   [get_ports { uart_txd }]
set_false_path -from [get_ports { uart_rxd }]

## User LEDs[0..7] (Bank 13, 2.5 V)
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
set_property -dict { PACKAGE_PIN B22  IOSTANDARD LVCMOS12 } [get_ports { rst_btn }]; #IO_L20N_T3_16 Sch=btnc
set_property -dict { PACKAGE_PIN E22  IOSTANDARD LVCMOS12 } [get_ports { sw[0] }];   #IO_L22P_T3_16 Sch=sw[0]
set_false_path -from [get_ports { rst_btn sw[*] }]

## -----------------------------------------------------------------------------
## Digilent Pmod I2S2 on Pmod Header JB (PRIMARY — Bank 34, 3.3 V, 0-ohm shunts)
## JB is recommended over JA because 24.576 MHz MCLK exceeds JA's 10 MHz guidance.
## Top row (pins 1-4) = D/A (TX / Line Out); Bottom row (pins 7-10) = A/D (RX / Line In).
## -----------------------------------------------------------------------------
set_property -dict { PACKAGE_PIN V9   IOSTANDARD LVCMOS33 } [get_ports { i2s2_tx_mclk }];  #IO_L21P_T3_DQS_34 Sch=jb_p[1] (J1 pin 1: TX_MCLK)
set_property -dict { PACKAGE_PIN V8   IOSTANDARD LVCMOS33 } [get_ports { i2s2_tx_lrck }];  #IO_L21N_T3_DQS_34 Sch=jb_n[1] (J1 pin 2: TX_LRCK)
set_property -dict { PACKAGE_PIN V7   IOSTANDARD LVCMOS33 } [get_ports { i2s2_tx_sclk }];  #IO_L19P_T3_34 Sch=jb_p[2]     (J1 pin 3: TX_SCLK)
set_property -dict { PACKAGE_PIN W7   IOSTANDARD LVCMOS33 } [get_ports { i2s2_tx_sdin }];  #IO_L19N_T3_VREF_34 Sch=jb_n[2] (J1 pin 4: TX_SDIN)
set_property -dict { PACKAGE_PIN W9   IOSTANDARD LVCMOS33 } [get_ports { i2s2_rx_mclk }];  #IO_L24P_T3_34 Sch=jb_p[3]     (J1 pin 7: RX_MCLK)
set_property -dict { PACKAGE_PIN Y9   IOSTANDARD LVCMOS33 } [get_ports { i2s2_rx_lrck }];  #IO_L24N_T3_34 Sch=jb_n[3]     (J1 pin 8: RX_LRCK)
set_property -dict { PACKAGE_PIN Y8   IOSTANDARD LVCMOS33 } [get_ports { i2s2_rx_sclk }];  #IO_L23P_T3_34 Sch=jb_p[4]     (J1 pin 9: RX_SCLK)
set_property -dict { PACKAGE_PIN Y7   IOSTANDARD LVCMOS33 } [get_ports { i2s2_rx_sdout }]; #IO_L23N_T3_34 Sch=jb_n[4]     (J1 pin 10: RX_SDOUT)

## Alternate Pmod Header JA mapping (Bank 14, 3.3 V, 200-ohm series resistors — <10 MHz recommended):
## Uncomment ONLY when replacing the JB block above (never leave both active).
#set_property -dict { PACKAGE_PIN AB22 IOSTANDARD LVCMOS33 } [get_ports { i2s2_tx_mclk }];  #IO_L10N_T1_D15_14 Sch=ja[1]
#set_property -dict { PACKAGE_PIN AB21 IOSTANDARD LVCMOS33 } [get_ports { i2s2_tx_lrck }];  #IO_L10P_T1_D14_14 Sch=ja[2]
#set_property -dict { PACKAGE_PIN AB20 IOSTANDARD LVCMOS33 } [get_ports { i2s2_tx_sclk }];  #IO_L15N_T2_DQS_DOUT_CSO_B_14 Sch=ja[3]
#set_property -dict { PACKAGE_PIN AB18 IOSTANDARD LVCMOS33 } [get_ports { i2s2_tx_sdin }];  #IO_L17N_T2_A13_D29_14 Sch=ja[4]
#set_property -dict { PACKAGE_PIN Y21  IOSTANDARD LVCMOS33 } [get_ports { i2s2_rx_mclk }];  #IO_L9P_T1_DQS_14 Sch=ja[7]
#set_property -dict { PACKAGE_PIN AA21 IOSTANDARD LVCMOS33 } [get_ports { i2s2_rx_lrck }];  #IO_L8N_T1_D12_14 Sch=ja[8]
#set_property -dict { PACKAGE_PIN AA20 IOSTANDARD LVCMOS33 } [get_ports { i2s2_rx_sclk }];  #IO_L8P_T1_D11_14 Sch=ja[9]
#set_property -dict { PACKAGE_PIN AA18 IOSTANDARD LVCMOS33 } [get_ports { i2s2_rx_sdout }]; #IO_L17P_T2_A14_D30_14 Sch=ja[10]

## -----------------------------------------------------------------------------
## Onboard Realtek RTL8211E-VL Gigabit Ethernet PHY (RGMII, M1/M2 bring-up)
## Data/Clock/MDIO/INT/PME: Bank 13 (2.5 V fixed -> LVCMOS25)
## Active-low PHY reset:    Bank 34 (3.3 V fixed -> LVCMOS33)
## -----------------------------------------------------------------------------
set_property -dict { PACKAGE_PIN V13  IOSTANDARD LVCMOS25 } [get_ports { eth_rxck }];   #IO_L13P_T2_MRCC_13 Sch=eth_rxck
set_property -dict { PACKAGE_PIN W10  IOSTANDARD LVCMOS25 } [get_ports { eth_rxctl }];  #IO_L10N_T1_13 Sch=eth_rxctl
set_property -dict { PACKAGE_PIN AB16 IOSTANDARD LVCMOS25 } [get_ports { eth_rxd[0] }]; #IO_L2P_T0_13 Sch=eth_rxd[0]
set_property -dict { PACKAGE_PIN AA15 IOSTANDARD LVCMOS25 } [get_ports { eth_rxd[1] }]; #IO_L4P_T0_13 Sch=eth_rxd[1]
set_property -dict { PACKAGE_PIN AB15 IOSTANDARD LVCMOS25 } [get_ports { eth_rxd[2] }]; #IO_L4N_T0_13 Sch=eth_rxd[2]
set_property -dict { PACKAGE_PIN AB11 IOSTANDARD LVCMOS25 } [get_ports { eth_rxd[3] }]; #IO_L7P_T1_13 Sch=eth_rxd[3]

set_property -dict { PACKAGE_PIN AA14 IOSTANDARD LVCMOS25 } [get_ports { eth_txck }];   #IO_L5N_T0_13 Sch=eth_txck
set_property -dict { PACKAGE_PIN V10  IOSTANDARD LVCMOS25 } [get_ports { eth_txctl }];  #IO_L10P_T1_13 Sch=eth_txctl
set_property -dict { PACKAGE_PIN Y12  IOSTANDARD LVCMOS25 } [get_ports { eth_txd[0] }]; #IO_L11N_T1_SRCC_13 Sch=eth_txd[0]
set_property -dict { PACKAGE_PIN W12  IOSTANDARD LVCMOS25 } [get_ports { eth_txd[1] }]; #IO_L12N_T1_MRCC_13 Sch=eth_txd[1]
set_property -dict { PACKAGE_PIN W11  IOSTANDARD LVCMOS25 } [get_ports { eth_txd[2] }]; #IO_L12P_T1_MRCC_13 Sch=eth_txd[2]
set_property -dict { PACKAGE_PIN Y11  IOSTANDARD LVCMOS25 } [get_ports { eth_txd[3] }]; #IO_L11P_T1_SRCC_13 Sch=eth_txd[3]

set_property -dict { PACKAGE_PIN AA16 IOSTANDARD LVCMOS25 } [get_ports { eth_mdc }];    #IO_L1N_T0_13 Sch=eth_mdc
set_property -dict { PACKAGE_PIN Y16  IOSTANDARD LVCMOS25 } [get_ports { eth_mdio }];   #IO_L1P_T0_13 Sch=eth_mdio
set_property -dict { PACKAGE_PIN Y14  IOSTANDARD LVCMOS25 } [get_ports { eth_int_b }];  #IO_L6N_T0_VREF_13 Sch=eth_int_b
set_property -dict { PACKAGE_PIN W14  IOSTANDARD LVCMOS25 } [get_ports { eth_pme_b }];  #IO_L6P_T0_13 Sch=eth_pme_b
set_property -dict { PACKAGE_PIN U7   IOSTANDARD LVCMOS33 } [get_ports { eth_rst_b }];  #IO_25_34 Sch=eth_rst_b

## 125 MHz RGMII RX clock (asynchronous to board clk100; CDC via async FIFOs)
create_clock -name eth_rxck -period 8.000 -waveform {0.000 4.000} [get_ports { eth_rxck }]
set_clock_groups -asynchronous -group [get_clocks clk100] -group [get_clocks eth_rxck]

## Async/slow PHY management & status pins
set_false_path -to   [get_ports { eth_rst_b eth_mdc }]
set_false_path -from [get_ports { eth_int_b eth_pme_b eth_mdio }]
set_false_path -to   [get_ports { eth_mdio }]

## Optional CPU_RESETN (active-low push button, Bank 35 DDR3 1.5 V — commented out):
#set_property -dict { PACKAGE_PIN G4   IOSTANDARD LVCMOS15 } [get_ports { cpu_resetn }]; #IO_L12N_T1_MRCC_35 Sch=cpu_resetn
