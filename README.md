# Open 1U DSP Mixer & Audio Interface (`diy-aes67-mixer`)

An open-source **1U rackmount** (`~1.0 kg` target core / `~3.2 kg` populated rack build) digital mixer, network audio interface, and low-latency VST3 offload engine built around a **Xilinx Artix-7 FPGA (`XC7A100T-FGG484`, `XC7A200T` footprint upgrade)** and a **`CH32H417` control host**. It provides **16 analog inputs**, **16 balanced analog outputs**, **AES67 / PTPv2 / USB audio**, **`32×32` @ `96 kHz` PCIe VST3 offload**, **open third-party LVDS expansion ports**, **`SURF v1` / Mixing Station / `mixer-control`** remote control, and **multi-unit stacking** (`Unit A` master + `Unit B` worker over `1 Gbps` Ethernet or LVDS).

Paired with a companion **1U passive patchbay** for wireless receivers, in-ear monitor (IEM) transmitters, and 4 transformer-routable vocal channels.

## Dual-Duty Capability: Live FOH/IEM + Studio Recording

The same `1U` hardware serves two complete roles with **zero hardware changes**—just a scene/profile switch:

1. **Live FOH & In-Ear Monitoring (Standalone Touring Rig):**
   - Runs standalone via `mixer-control` / Mixing Station over the **`SURF v1`** control protocol ([docs/19](docs/19-dsp-control-graph-and-surface-protocol.md)).
   - Routes `32` strips → `32` mix buses → Main → Matrix with **per-bus `pdc_bypass`** so live IEM mixes stay ultra-low-latency even while FOH buses run heavier inserts.
   - Integrates directly with wireless mic/IEM **WMAS Baseband** over synchronous `LVDS_25` (`Bank 34`) and runs real commercial **VST3 plugins** (amp sims, vocal chains, reverbs) on the PCIe offload host (`8`-sample DMA @ `96 kHz`) protected by a **`4`-sample (`~41.7 µs`) hardware watchdog dry crossfade**.
   - Optional Ableton Live backing-track/click integration can fire song-by-song `SCENE_RECALL`, `PARAM_SET`, and tempo sync over `SURF v1`.
2. **Studio Tracking & Zero-Latency Cue Monitoring (Pro Tools & Ableton Live):**
   - Connects to a DAW over **AES67** or **USB** to deliver an **HDX + MTRX Studio-class** tracking workflow via the companion `mixer-daw-bridge` ([docs/20](docs/20-daw-studio-bridge.md)):
     - **Monitor-Only (Comfort Cue):** Records dry preamp/ADC tracks into the DAW while live inputs run through the FPGA strip and/or `8`-sample PCIe VST3 host into the artists' cue mixes, leaving the DAW free to run heavy, latency-tolerant mix plugins on playback.
     - **Print / Commit:** Taps strips post-DSP / post-insert into the DAW record feed when engineers want to commit tracking processing to disk.
     - **DAW Control & Recall:** Mirrors cue sends, mutes, record-arm, and punch-in crossfades via **Pro Tools EUCON** (passed through to `mixer-control` so the same physical surface controls both Live FOH and Pro Tools) or an **Ableton Live Python Remote Script**, paired with a unified JUCE companion plugin (`VST3`/`AU` + `AAX`) for track binding and session preset recall.
   - **Shared Studio-to-Stage Rig:** An indie band can dial in preamps, transformer vocal channels, and VST3 guitar/vocal chains during studio tracking and take the exact same `1U` rack and presets straight on tour.
   - **Dedicated 1U Studio Hub Extension (`GAP-22`):** For Atmos room calibration and reference-grade studio monitoring ([docs/21](docs/21-studio-hub-spq-and-io-upgrades.md)), the same Artix-7 `FGG484`/`FBG484` core extends to a `512×512` 1:N patchbay + `256×16` monitor summing split, BRAM-backed `16 ch × 16 SVF` (`256`-filter) SPQ room EQ + fractional speaker delay, and a 1U studio carrier variant adding `2×` ADAT optical, BNC Word Clock, flagship `ES9038PRO`/`ES9028PRO` DACs, and flagship Ch 1–4 tracking ADCs inside Bank 35's spare I/O budget.

## Key Hardware & Architecture Features
- **Artix-7 FPGA DSP & Non-Blocking Crossbar (`ECO-001`):** `XC7A100T-FGG484` (`48 kHz` bring-up / `96 kHz` dimensioning) with non-blocking `tdm_crossbar_router`, `SVF/TPT` 5-band EQ (`Q2.33`), RMS/peak compressor, automatic delay compensation (`PDC` + Insert Ping) with per-bus `pdc_bypass`, and hardware `3`-port Gigabit Ethernet switch (`2×` RGMII PHYs, `ST 2022-7` capable, in-FPGA AES67 RTP `L24`).
- **PCIe Gen2 ×1 Floating-Point VST3 Offload (`GAP-11` / `ECO-004`):** Direct `32×32` @ `96 kHz` zero-copy DMA (`8`-sample blocks, `20`-sample dry-align BRAM delay, `4`-sample watchdog dry crossfade, frozen `BAR0` MMIO v1.0) to either an embedded **Windows 11 IoT Enterprise x86-64 PC (`AAEON COM-MTHC6`)** over direct PEG 4.0 PCIe or an **Apple Silicon M4 Mac mini** over Thunderbolt 4 PCIe.
- **Open Third-Party LVDS Expansion (`GAP-19` / `ECO-003`):** Both `2.5 V` `LVDS_25` banks (`Bank 34` Port 1 and `Bank 16` Port 2) expose a published, buffered, ESD-protected synchronous audio/control protocol (`LVDS-EXP v1.x`) with a frozen 64-byte `I2C` DNA EEPROM manifest for first-party WMAS / `Unit A↔B` stacking and third-party modules.
- **Control Host & External Surface Protocol (`ECO-002` / `ECO-005`):** `CH32H417` C99 control core (`dsp_ctrl_graph`, `mixer_surface_bridge`, `ctrl_dfac_bridge`) acts as the single source of truth for per-strip chains, DAG cycle checking, atomic `scene_epoch` commits, `+48 V`/relay safety interlocks, and `SURF v1` thin-client control (`mixer-control`, Mixing Station, `mixer-daw-bridge`).
- **Analog Front-End & 2U Rack Split:**
  - **1U Main Unit:** `12×` front XLR/TRS combo jacks with relay-switched `-20 dB` pads (`K_LINE`) and `+48 V` safety interlocks (`GAP-06` preamp selection: `THAT1580`/`PGA2500` vs. `THAT6263`), `1/4"` headphone cue jack (`PCM5102A` + `TPA6120A2`), `ST7789` LCD + push-encoder; rear `1×` DB25 input (4 vocal channels through a `4×2` relay matrix & 2 Mu-metal transformers), `8×` male XLR outputs, `1×` DB25 output (8 IEM channels), `2×` RJ45/EtherCON (`1 Gbps`), `USB-C`, LVDS expansion ports, and `IEC C14` mains inlet.
  - **1U Patchbay:** Wireless receiver outputs, half-normalled IEM transmitter inputs (`Out 9–16`), DB25 links to the 4 transformer-routable inputs, and 4 spare front pass-through jacks.
- **Deterministic Clocking:** PTPv2-disciplined **`24.576 MHz` VCXO + 16-bit DAC servo** (or `CS2100-CP` `CLK_IN` fallback) + `CDCLVC1108` fanout buffer, exporting synchronous `2 kHz` (`500 µs`) `SUPERFRAME_SYNC`.

## Repository Organization
- **`spec/sections/`** — Compiled 5-section master specification (`make pdf` → `build/diy-aes67-mixer-spec.pdf`):
  - [Section A — System & Latency](spec/sections/a-system.md)
  - [Section B — Analog Front-End & Clocking](spec/sections/b-analog-and-clocking.md)
  - [Section C — Artix-7 FPGA DSP & I/O Banks](spec/sections/c-fpga-dsp-and-routing.md)
  - [Section D — Control Host (`CH32H417`), AES67 & Stacking](spec/sections/d-network-control-and-stacking.md)
  - [Section E — RTL Acceptance Standards & Milestones](spec/sections/e-verification-and-standards.md)
- **`params/`** — Single source of truth for numerical budgets (`*.yaml`), checked by `tools/check_params.py` and exported via `tools/export_json.py`.
- **`fpga/`** — Frozen `golden/` oracle & contracts, synthesizable Artix-7 `rtl/`, `sim/` (`Verilator`/`cocotb` Tier-1, `Icarus` 4-state reset, `SymbiYosys` formal), and Vivado `syn/` scripts.
- **`firmware/`** — `CH32H417` C99 control core (`dsp_ctrl_graph`, `dsp_fpga_lower`, `mixer_surface_bridge`, `ctrl_dfac_bridge`, `aes67_rtp_l24`, `aes67_sdp_sap`) and unit/interop tests.
- **`eco/`** — Open decision backlog ([eco/BACKLOG.md](eco/BACKLOG.md)), accepted ECOs (`ECO-001`–`ECO-006`), and [eco/TEMPLATE.md](eco/TEMPLATE.md).
- **`reports/`** — Bench captures, `Gate A1/A2/B1/B2` logs, and verification evidence ([reports/README.md](reports/README.md)).
- **`tools/`** — Parameter checks (`check_params.py`), verification runner (`verify.py`), PCIe DMA bridge model, and EEPROM/codec utilities.

## Detailed Engineering Notes (`docs/`)
- [01 — Architecture & Routing](docs/01-architecture.md)
- [02 — Pinout, Clocks & Buses](docs/02-pinout-and-clocks.md)
- [03 — Signal Layers & Latency](docs/03-signal-and-latency.md)
- [04 — Chips, SDKs & Libraries](docs/04-sdks-and-chips.md)
- [05 — Unit A/B Stacking Protocol & Failover](docs/05-stacking-protocol.md)
- [06 — Gigabit Ethernet & AES67 Bring-Up](docs/06-gigabit-aes67-bringup.md)
- [07 — DSP Compute Budget & Benchmark Gate *(archived MCU baseline)*](docs/07-dsp-compute-and-benchmark-gate.md)
- [08 — Analog Headroom, Clock Servo & Stacking TODO](docs/08-analog-headroom-and-clock-servo.md)
- [09 — Verification & Acceptance Plan](docs/09-verification-plan.md)
- [10 — STM32H723 Pre-Benchmark Cycle & Memory Model *(archived MCU baseline)*](docs/10-stm32h7-pre-bench-model.md)
- [11 — Artix-7 FPGA DSP & Routing Architecture](docs/11-fpga-dsp-architecture.md)
- [12 — Artix-7 Chip, Dev Board & AES67 Stack Selection](docs/12-fpga-chip-and-board-selection.md)
- [13 — FPGA DSP RTL Acceptance Standards](docs/13-fpga-dsp-rtl-acceptance-standards.md)
- [14 — M4 Mac mini / Windows PC PCIe VST3 Host & Hybrid Audio](docs/14-m4-mac-thunderbolt-pcie-vst3-host.md)
- [15 — External Air-Gapped 4-Channel AES67 ↔ Guest Dante Bridge](docs/15-aes67-guest-dante-bridge.md)
- [16 — Open Third-Party LVDS Expansion Ports & Development Kit](docs/16-open-lvds-expansion-and-devkit.md)
- [17 — FPGA Formal Verification Engineering & Strength Ledger](docs/17-fpga-formal-verification-engineering.md)
- [18 — Verification Toolchain & Workflow](docs/18-verification-toolchain.md)
- [19 — DSP Control Graph, Scene Format & External Control Surface Protocol](docs/19-dsp-control-graph-and-surface-protocol.md)
- [20 — DAW & Studio Monitoring Bridge (Pro Tools & Ableton Live)](docs/20-daw-studio-bridge.md)
- [21 — Studio Hub SPQ Room-Correction DSP & Hardware I/O Upgrades](docs/21-studio-hub-spq-and-io-upgrades.md)
