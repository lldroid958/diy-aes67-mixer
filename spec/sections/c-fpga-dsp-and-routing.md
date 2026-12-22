# Section C — Artix-7 FPGA DSP, Crossbar & I/O Banks

*(Detailed notes: `docs/11-fpga-dsp-architecture.md`, `docs/12-fpga-chip-and-board-selection.md`, `docs/14-m4-mac-thunderbolt-pcie-vst3-host.md`; parameters: `params/fpga_and_latency.yaml`.)*

## C.1 Device, Package & I/O Bank Allocation (`FGG484` / `FBG484`)
- **Dev Board (LOCKED, `ECO-001`):** **Digilent Nexys Video (`XC7A200T-1SBG484C`)** (`RTL8211` `1 Gbps` RGMII, `512 MB` DDR3, `740` DSP48E1, `~1.6 MB` BRAM; `openFPGALoader -b nexysVideo`) + `Pmod I2S2` for `Gate B2` (avoid Arty A7 `10/100` Ethernet).
- **Production Density (LOCKED, `ECO-001`):** `XC7A100T-FGG484` default populate (`-2` initial speed grade; `116`-ch `96 kHz` @ `147.456 MHz` estimated at `~14%` DSP48E1 `26–34 / 240`, `~20%` BRAM36 `27 / 135`, `~37%` LUTs `~23.2k / 63.4k`, `PENDING_MEASUREMENT`). Footprint-compatible upgrade to `XC7A200T-FBG484` if post-route LUT > `80%`, BRAM36 > `80%`, or WNS < `0` after 3 Pareto sweeps, or for on-chip BRAM multi-second FDN reverbs.
- **HR Bank Allocation (`FGG484` — `5` Banks × `50` I/Os):**
  - Banks `14`, `15` (`2.5 V`): `PHY 1`, `PHY 2` (`RGMII` recommended; `MRCC/SRCC` → `BUFIO + BUFR` localized RX capture).
  - Bank `34` (`2.5 V`, `LVDS_25` / `DIFF_TERM = TRUE`): Retained **WMAS Baseband LVDS** link (`4×` TX + `4×` RX + `TX_CLK` + `RX_CLK` = `10` of `24` diff pairs; `14` pairs spare).
  - Bank `16` (`2.5 V`, `LVDS_25`): Spare / optional co-located `Unit A ↔ Unit B` LVDS link.
  - Bank `35` (`3.3 V` to match `CH32H417` + codecs): `10` pins `CH32H417` `32×32` USB `4× TDM8` + `5` pins `SPI2`/IRQ + `5` pins local codecs + `~12–16` pins clocks/mgmt (including `PCIE_PERST_N`) = `~32–36 / 50` I/Os.
- **GTP Quad (`Bank 216`, `4` Transceivers) — PCIe Gen2 `32×32` Mac (TB4) or Windows PC (`COM-MTHC6`) VST3 Stream (`GAP-11`, banks reserved by `ECO-001`):**
  - **PCIe Gen2 ×1** (`MGTREFCLK0_216` `F6/E6`, `TX0/RX0` `B4/A4`, `B8/A8`; verify exact `FGG484` coordinates against UG475) bridged via `JHL7440`/`JHL8440` Thunderbolt 3/4 (Mac) or CPU-direct PEG 4.0 EP1 (`AAEON COM-MTHC6` Windows PC) provides `~400 MB/s` usable vs. `12.288 MB/s` per direction needed for `32×32` @ `96 kHz` (`32-bit`), leaving `3` GTP lanes free for optional `SFP+` (`Unit A + Unit B` stacking).
  - **Zero-Glitch Insert Rules:** Artix-7 XDMA bus-masters both writes and reads paced by the `96 kHz` sample counter across async FIFOs; dry channels pass through a `20`-sample (`~208 µs` @ `96 kHz`) BRAM phase-alignment delay (`8`-sample DMA block), with a `4`-sample (`~41.7 µs`) hardware watchdog crossfade to dry on missed deadlines.

## C.2 DSP Engine & Direct Synchronous Interconnect
- **Filter Topology (Locked):** **Simper `SVF/TPT`** (`g = tan(π f0 / fs)`, `k = 1/Q`, `Q2.33` coeffs, `48`-bit `Q5.43` full-precision recursive state, round-to-nearest), dimensioned for `96 kHz` (`20 Hz Q10 +18 dB`), brought up at `48 kHz` first (`Gate A1` passed in `reports/GATE-A1-svf-tpt.md`).
- **Direct Synchronous Link (Future Expansion):** Retained `Bank 34` `LVDS_25` (or `3` spare `GTP` lanes in `Bank 216` when PCIe runs at `×1`) for `< 2 m` WMAS IEM loops and co-located `Unit A + Unit B` rack stacking (`~60–85 µs` round-trip @ `48 kHz`).
