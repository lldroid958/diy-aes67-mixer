# Section C — Artix-7 FPGA DSP, Crossbar & I/O Banks

*(Detailed notes: `docs/11-fpga-dsp-architecture.md`, `docs/12-fpga-chip-and-board-selection.md`; parameters: `params/fpga_and_latency.yaml`.)*

## C.1 Device, Package & I/O Bank Allocation (`FGG484` / `FBG484`)
- **Dev Board (`GAP-04`):** Recommended **Digilent Nexys Video (`XC7A200T`)** (`RTL8211` `1 Gbps` RGMII, `512 MB` DDR3, `740` DSP48E1, `~1.6 MB` BRAM) + `Pmod I2S2` for `Gate B2` (avoid Arty A7 `10/100` Ethernet).
- **Production Density (`GAP-02`):** `XC7A100T-FGG484` fits a `116`-channel `96 kHz` (`147.456 MHz` = `1,536 × 96 kHz`) strip/crosspoint/AES67 engine in `~14%` DSP48E1 (`26–34 / 240`), `~20%` BRAM36 (`27 / 135`), and `~37%` LUTs (`~23.2k / 63.4k`). Step up to `XC7A200T-FGG484` only for on-chip BRAM multi-second FDN reverbs (`~1 s` tails).
- **HR Bank Allocation (`FGG484` — `5` Banks × `50` I/Os):**
  - Banks `14`, `15` (`2.5 V`): `PHY 1`, `PHY 2` (`MRCC/SRCC` → `BUFIO + BUFR` localized RX capture).
  - Banks `16`, `34` (`2.5 V`, `LVDS_25` / `DIFF_TERM = TRUE`): `2×` FPGA-to-FPGA / WMAS LVDS links (or move to `GTP` transceivers at `4` pins/link to free both banks).
  - Bank `35` (`3.3 V` to match `CH32H417` + codecs): `10` pins `CH32H417` `32×32` USB `4× TDM8` + `5` pins `SPI2`/IRQ + `5` pins local codecs + `~12–16` pins clocks/mgmt = `~32–36 / 50` I/Os.

## C.2 DSP Engine & Direct Synchronous Interconnect
- **Filter Topology (Locked):** **Simper `SVF/TPT`** (`g = tan(π f0 / fs)`, `k = 1/Q`, `Q2.33` coeffs, `48`-bit `Q5.43` full-precision recursive state, round-to-nearest), dimensioned for `96 kHz` (`20 Hz Q10 +18 dB`), brought up at `48 kHz` first (`Gate A1` passed in `reports/GATE-A1-svf-tpt.md`).
- **Direct Synchronous Link (Future Expansion):** Optional `1× SFP+` (`GTP`) or LVDS port for `< 2 m` WMAS IEM loops and co-located `Unit A + Unit B` rack stacking (`~60–85 µs` round-trip @ `48 kHz`).
