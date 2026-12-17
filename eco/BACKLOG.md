# Engineering Change Orders & Open Decision Backlog

Tracks every open architectural gap and pending hardware/firmware decision before PCB schematic capture and RTL freeze.

| ID | Area | Open Decision / Gap | Blocker For | Spec Ref | Status |
|---|---|---|---|---|---|
| **GAP-01** | Network / AES67 | **AES67 Ownership:** `CH32H417` `1 Gbps` RGMII (`Option A`) vs. Artix-7 FPGA `verilog-ethernet` + `malarisch/AES67` (`Option B`) vs. `Zynq-7000` (`XC7Z020` `CLG484`) | Mainboard RGMII PHY wiring | [docs/12](../docs/12-fpga-chip-and-board-selection.md) | `OPEN` |
| **GAP-02** | FPGA Silicon | **Production Density:** `XC7A100T-FGG484` (`~14–37%` @ `116`-ch `96 kHz`) vs. `XC7A200T-FGG484` (on-chip BRAM multi-second FDN reverb) | Production BOM & Pareto sweeps | [docs/12](../docs/12-fpga-chip-and-board-selection.md) | `OPEN` |
| **GAP-03** | Stacking PHY | **Dual-RJ45 Topology:** `2×` RGMII PHYs wired to FPGA vs. `1×` PHY + Gigabit switch IC (`KSZ9893`/`RTL8367`) | Mainboard Ethernet schematic | [docs/12](../docs/12-fpga-chip-and-board-selection.md) | `OPEN` |
| **GAP-04** | Dev Hardware | **Dev Board Sign-Off:** `Nexys Video` (`XC7A200T`) + `Pmod I2S2` vs. budget `100T` (`Numato Nereid` / `QMTech`) | Board XDC & `openFPGALoader` CI | [docs/12](../docs/12-fpga-chip-and-board-selection.md) | `OPEN` |
| **GAP-05** | Stacking Control | **`UDP 0xDFAC` Reliability:** ACK/retry semantics, idempotent sequence numbers, and safe-state policy on lost `SCENE_RELAY` (`+48 V` / relays) packets | Stacking control firmware | [docs/05](../docs/05-stacking-protocol.md) | `DEFERRED` |
| **GAP-06** | Analog Front-End | **Mic Preamp Selection:** `THAT1580`/`PGA2500` (`0–65 dB`) vs. `THAT6263` + `TLV320ADC5140` internal PGA (bench EIN & `-20 dB` H-pad noise floor) | 16-ch analog schematic (`M3B`) | [docs/08](../docs/08-analog-headroom-and-clock-servo.md) | `OPEN` |
| **GAP-07** | WMAS Sync | **Coherent `40.000 MHz` ↔ `24.576 MHz` Sync:** Export `2 kHz` (`500 µs`) / `1 PPS` sync into WMAS jitter cleaner (`Si5345`/`LMK04828`) + `SUPERFRAME_SYNC` strobe | Future WMAS LVDS integration | [docs/11](../docs/11-fpga-dsp-architecture.md) | `FUTURE` |
| **GAP-08** | RTL Pipeline | **Phase 0 Tier-2 Python Vetting:** `biquad_cascade.yaml` (`SVF/TPT`, `Q2.33` coeffs, `Q5.43` state @ `48 kHz` & `96 kHz`) passed `Gate A1` (`8/8` green in `reports/GATE-A1-svf-tpt.md`); contract frozen for Phase 1 RTL | Pilot Module 1 RTL coding | [docs/13](../docs/13-fpga-dsp-rtl-acceptance-standards.md) | `DONE` |
| **GAP-09** | RTL Pipeline | **Compressor Phase 0 Tier-2 Vetting:** `compressor.yaml` (`Q1.23` data, `Q9.15` GR + `Q0.31` residue, `Q2.46` RMS, `Q0.31` coeffs, `Q5.27` gain @ `48 kHz` & `96 kHz`) passed `Gate A1` (`15/15` green in `reports/GATE-A1-compressor.md`); contract frozen for Phase 1 RTL | Compressor Phase 1 RTL coding | [docs/13](../docs/13-fpga-dsp-rtl-acceptance-standards.md) | `DONE` |
