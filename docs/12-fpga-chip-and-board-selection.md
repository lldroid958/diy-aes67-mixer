# Artix-7 Chip, Dev Board & AES67 Stack Selection

This document captures the Artix-7 development board evaluation, the open-source Gigabit/AES67 RTL stack recipe, Vivado CI/pipeline adjustments, and **explicit open decision gaps** that must be resolved before custom PCB schematic capture.

---

## 1. Development Board Selection (Avoid the `10/100` Gotcha)

> [!WARNING]
> **The Arty A7 (`XC7A35T` / `XC7A100T`) onboard Ethernet is `10/100` MII only**—it cannot exercise `1 Gbps` RGMII or full AES67 networking.

| Board | FPGA | Ethernet / RAM | Est. Price | Fit & Tradeoffs |
|---|---|---|---|---|
| **Digilent Nexys Video** *(Recommended)* | `XC7A200T` (`740` DSP48E1, `~1.6 MB` BRAM) | Onboard `RTL8211` `1 Gbps` RGMII PHY, `512 MB` DDR3 | `~$450–500` | **Minimum-risk default.** Maintained LiteX `nexys_video` pinout/timing reference; `200T` fits an 8-line FDN reverb (`~1 s` tails) in BRAM plus `96 kHz`, SRC, and full pipeline scope. |
| **Numato Nereid** *(Budget Alt)* | `XC7A100T` | `1 Gbps` Ethernet (verify PHY on current rev) | `~$200` | Lower cost, `100T` density; verify current hardware revision PHY/constraints before ordering. |
| **QMTech `100T` + GbE Daughterboard** *(Budget Alt)* | `XC7A100T` | Daughterboard `1 Gbps` | `~$100–150` | Community-proven, but weaker official documentation and smaller agent reference corpus. |

- **Early Audio Bring-Up (`Gate B2`):** Add a **`Pmod I2S2` (`~$40`)** for stereo `I2S` codec loopback (`Gate B2`); real TDM8 codecs (`4× TLV320ADC5140`, `2× PCM3168A`) live on the custom carrier later. Note that **`Gate B1` (digital bit-exact)** requires no audio hardware at all (pattern RAM → DUT → capture RAM over JTAG/UART).

---

## 2. FPGA AES67 + DSP Stack Recipe

If AES67 moves into the Artix-7 alongside DSP and routing:
- **MAC + UDP/IP + PTP Hardware Timestamping:** `alexforencich/verilog-ethernet` (open-source Verilog; MAC with `ptp_clock` / `ptp_perout` hardware timestamping, plus ARP/ICMP/UDP/IP offload).
- **PTP Servo / BMCA + RTP + TDM Engines:** Port from `malarisch/AES67` (VHDL; Vivado supports mixed Verilog/VHDL). The MAC/PHY/timestamp layer is solved; the AES67 layer is a port (budget days-to-weeks, not hours).
- **Clocking (`24.576 MHz` VCXO + DAC Servo):** Keep the `PTPv2`-disciplined `24.576 MHz` VCXO + 16-bit DAC servo → `MMCM ×4 = 98.304 MHz` DSP fabric clock, and clean `24.576 MHz` `MCLK` directly from the VCXO (zero NCO jitter on converters).
- **`CH32H417` Role Shrinks (Soft-Real-Time Console Host):** If AES67 runs in the FPGA, `CH32H417` drops `lwIP`/AES67 and becomes the low-risk console host: `USB 2.0 HS` (`32×32` UAC2 ↔ `SAI` TDM8 pipe), Mixing Station bridge, front-panel UI (`ST7789`/encoder), `I2C1` converter init, and safety-critical `SPI1` relay/`+48 V` discharge sequencing—pushing parameter/routing updates to the FPGA over `SPI2` (while the FPGA executes atomic `AUDIO_FSYNC` double-buffering and mute-fade ramps).
  - *Boundary 1 — Mixing Station Network Path:* If `1 Gbps` RGMII moves to the FPGA, Mixing Station UDP/TCP packets must either be forwarded from `verilog-ethernet` to `CH32H417` over `SPI2`, or `CH32H417` can expose its internal `10/100M` PHY as a dedicated control-plane port.
  - *Boundary 2 — VCXO DAC Servo Loop:* If `PTPv2` hardware timestamps live inside the FPGA, either let the FPGA drive the VCXO 16-bit DAC directly (zero-latency loop) or stream PTP phase/frequency error to `CH32H417` at a fixed cadence.

### RGMII Bring-Up Checklist (Primary Hardware Risk)
1. **PHY Straps:** Verify `RGMII` mode and `RTL8211` internal TX/RX delay straps (eliminating the FPGA-side `90°` `TXC` shift).
2. **IO Timing Primitives:** Drive `TXC` via `ODDR` forwarding (or `MMCM` phase-shifted `125 MHz`); capture `RXD`/`RXCTL` through **`IDELAYE2`** with `IDELAYCTRL` clocked at `200 MHz` refclk.
3. **Link Proof First:** Bring up `MDIO` initialization and prove link with `ping` against a PC before connecting any audio logic.

---

## 3. Vivado Pipeline Adjustments

- **Pinned Toolchain:** Pin one **Vivado ML Standard** version (free license covers Artix-7 including `XC7A200T`) inside a container; budget `4–8 GB` RAM per build (more for `200T`).
- **Two-Tier Pareto Sweeps:** Run overnight folding-factor Pareto sweeps targeting **`XC7A35T`/`100T`** as a fast utilization/timing proxy, and run final sign-off builds on **`XC7A200T`**.
- **Automated Hardware CI (`Gate B1`):** Use **`openFPGALoader`** (supports Nexys Video over FTDI JTAG without `hw_server`) + network-controlled power cycling so agents own the full program/run/capture loop.
- **Vendor-Neutral RTL:** Isolate Xilinx primitives (`MMCM`, `ODDR`, `IDELAYE2`, `IDELAYCTRL`) behind wrapper modules so the Lattice `ECP5` hedge remains viable.

---

## 4. Decision Gaps (Open — Must Resolve Before Schematic Capture)

> [!IMPORTANT]
> These four architectural/procurement decisions are **intentionally left open** and must be resolved before locking PCB schematics or FPGA pinouts:

1. **Gap 1 — AES67 Ownership (`CH32H417` vs. Artix-7 FPGA):**
   - `docs/11` initially placed AES67 on `CH32H417` (Phase 1) and FPGA (Phase 2). Adopting `verilog-ethernet` + `malarisch/AES67` moves `1 Gbps` AES67 into the Artix-7 immediately and obsoletes `CH32H417` `lwIP`/AES67 firmware.
   - *Blocker:* Determines whether the `1 Gbps` RGMII PHY(s) wire to `CH32H417` or directly to the Artix-7 FPGA on the mainboard schematic.
2. **Gap 2 — Production Artix-7 Silicon Density (`XC7A100T` vs. `XC7A200T`):**
   - Nexys Video (`200T`) is the recommended dev board, but production BOM cost vs. `96 kHz` / 8-line FDN reverb BRAM / dual-PHY AES67 utilization is not yet measured.
   - *Resolution Gate:* Decide `100T` vs. `200T` after overnight Vivado Pareto sweeps + `verilog-ethernet` / `malarisch` integration builds.
3. **Gap 3 — Dual-PHY Unit A/B Stacking Topology:**
   - Production stacking (`2×` RJ45/EtherCON) requires two Gigabit ports—either `2×` RGMII PHYs wired to the FPGA, or `1×` PHY + an onboard Gigabit switch IC (e.g., `KSZ9893` / `RTL8367`).
   - *Resolution Gate:* Dev on 1 port first; resolve dual-PHY vs. switch IC once Gap 1 (AES67 ownership) is locked.
4. **Gap 4 — Dev Board Purchase Sign-Off:**
   - Confirm **`Nexys Video` (`~$450–500`) + `Pmod I2S2` (`~$40`)** vs. budget `100T` alternatives (`Numato Nereid` / `QMTech`) before generating board-specific XDC constraints and `openFPGALoader` CI scripts.

---

## 5. Production Package & I/O Bank Allocation (`FGG484` / `FBG484`)

### A. The `2.5 V` HR Bank Rule (`LVDS_25`)
Unlike Kintex-7 or UltraScale devices with `1.8 V` High-Performance (HP) banks, **Artix-7 only has High-Range (HR) I/O banks**:
- **`LVDS_25` Requirement:** To transmit `LVDS_25` outputs or enable internal `100 Ω` termination (`DIFF_TERM = TRUE`) on LVDS inputs, the Artix-7 bank must be powered at **$V_{CCO} = 2.5\text{ V}$**.
- **Interfacing with `1.8 V` LVDS PHYs:**
  - *PHY → Artix-7 (RX):* `1.8 V` LVDS (~`1.2 V` common-mode) can be received directly in a `2.5 V` Artix-7 bank.
  - *Artix-7 → PHY (TX):* `LVDS_25` outputs ~`1.25 V` common-mode—verify maximum $V_{ICM}$ on the target PHY datasheet. *(Note: standard `RGMII` PHYs such as `RTL8211F` / `DP83867IR` use single-ended `2.5 V`/`3.3 V`/`1.8 V` LVCMOS rather than LVDS; `LVDS_25` applies when using LVDS PHYs or LVDS FPGA-to-FPGA links.)*

### B. Recommended Package: `FGG484` / `FBG484`
Smaller packages (`FTG256`, `CSG324`) only expose `3` I/O banks (`~72` differential pairs total), which is tight once `SPI`, codecs, `DDR3`, and config/JTAG are added. **`FGG484` / `FBG484`** (available across `XC7A35T`, `XC7A50T`, `XC7A75T`, `XC7A100T`, `XC7A200T`) provides **`5` full HR I/O banks** (`250` I/Os / `120` differential pairs; Bank `13` is unbonded on `35T`–`100T`, leaving Banks `14`, `15`, `16`, `34`, and `35` of `50` I/Os / `24` differential pairs each):

| Artix-7 Bank | Assigned Interface | $V_{CCO}$ | Clocking Resources Used |
|---|---|---|---|
| **Bank 14** | PHY 1 (`RX + TX` LVDS or RGMII) | `2.5 V` | `1` MRCC/SRCC pair (`BUFIO + BUFR`) for `RX_CLK` |
| **Bank 15** | PHY 2 (`RX + TX` LVDS or RGMII) | `2.5 V` | `1` MRCC/SRCC pair (`BUFIO + BUFR`) for `RX_CLK` |
| **Bank 16** | FPGA-to-FPGA / WMAS Link 1 (`RX + TX`) | `2.5 V` | `1` MRCC/SRCC pair (`BUFIO + BUFR`) for `RX_CLK` |
| **Bank 34** | FPGA-to-FPGA / Co-Located Stacking Link 2 (`RX + TX`) | `2.5 V` | `1` MRCC/SRCC pair (`BUFIO + BUFR`) for `RX_CLK` |
| **Bank 35** | System Control, Codecs & `CH32H417` (`SPI`, `TDM8`/`I2S`, resets, LEDs, UART, ref clocks) | `1.8 V` or `3.3 V` | Global / `MMCM` clock inputs |

### C. Clocking Architecture for 4 RX Buses & `GTP` Alternative
- **Localized RX Capture (`BUFIO` + `BUFR`):** Each HR bank has `4` clock-capable pairs (`2` MRCC, `2` SRCC) and `4` `BUFIO`/`BUFR` regional buffers. Routing each `RX_CLK` to an MRCC/SRCC pair in its assigned bank (`BUFIO` for high-speed `ISERDESE2` serial bit clock + `BUFR` for divided word clock / async FIFO write) keeps all 4 RX capture clocks localized without consuming global `BUFG` or `MMCM` resources.
- **Shared TX Clocking:** All 4 TX buses share a single `MMCM + BUFG` generating parallel TX data clocks and forwarded `TX_CLK` (`OSERDESE2`).
- **Bonus (`GTP` High-Speed Serial Transceivers):** Artix-7 `T` variants (`XC7A35T`–`XC7A200T`) include `4` to `16` dedicated `GTP` transceivers (up to `6.25–6.6 Gbps` per lane). Using `1` `GTP` lane per FPGA-to-FPGA link (`Aurora 8B/10B` or `64B/66B`) uses only `4` pins per link instead of `~10–12` LVDS pairs, freeing entire I/O banks if needed.
- **Pending Pin-Budget Check:** Once the exact PHY part numbers (LVDS vs. RGMII), Artix-7 density/speed grade (`-1`/`-2`/`-3`), and on-board vs. cabled FPGA-to-FPGA topology are locked, verify `ISERDESE2` max bit rate, pin budget, and termination.
