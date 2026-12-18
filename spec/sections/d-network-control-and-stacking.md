# Section D — Control Host (`CH32H417`), AES67 Network & Stacking

*(Detailed notes: `docs/05-stacking-protocol.md`, `docs/06-gigabit-aes67-bringup.md`, `docs/12-fpga-chip-and-board-selection.md`.)*

## D.1 `CH32H417` Control & Safety Host
- **Soft-Real-Time Console Host:** Owns `USB 2.0 HS` (`32×32` UAC2 ↔ FPGA `SAI` TDM8), Mixing Station bridge, `ST7789` LCD + push-encoder UI, `I2C1` converter init, safety-critical `SPI1` (`THAT6263`/`THAT1580` gain + `5× 74HC595` relays & `+48 V` discharge sequencing), and `SPI2` parameter/meter bridge to the FPGA.
- **Atomic FPGA Execution:** `CH32H417` pushes high-level parameter updates over `SPI2`; the Artix-7 FPGA commits double-buffered coefficients and mute-fade ramps atomically at `AUDIO_FSYNC`.

## D.2 `1 Gbps` AES67 / `PTPv2` Ownership (LOCKED — `ECO-001`)
- **Artix-7 FPGA AES67 Data-Plane (`GAP-01` Option B):** `alexforencich/verilog-ethernet` MAC (hardware `ptp_clock`/`ptp_perout` timestamps) + `malarisch/AES67` RTP `L24` / PTP servo / BMCA port in FPGA; FPGA drives the `24.576 MHz` VCXO `16`-bit DAC directly (`CS2100-CP` fallback retained via `CH32H417` `I2C1`).
- **Dual-RJ45 Topology (`GAP-03`):** `2×` `RTL8211F-CG` (`DP83867IR` alternate) RGMII PHYs on FPGA Banks `14`/`15` (`2.5 V`), implementing a `3`-port switch (`ST 2022-7` dual-path merge capable, `PENDING_MEASUREMENT`).
- **`CH32H417` Control Plane:** Uses its internal `10/100M` PHY as a dedicated Mixing Station control port (with `SPI2` forwarding fallback). Archived Option A (`CH32H417` RGMII) and `Zynq-7000` (`XC7Z020`, incompatible with `GAP-11` due to `0` GTP/PCIe) are documented in `docs/12`.

## D.3 Multi-Unit Stacking (`Unit A` Master + `Unit B` Worker)
- **Namespaces:** `A:In 1–16` / `B:In 1–16`, `A:Out 1–16` / `B:Out 1–16`, `A:Bus 1–32` / `B:Bus 1–32`, `A:Main` / `A:Matrix 1–8`.
- **Transport:** `1 Gbps` Ethernet (`AES67` + `PTPv2` + `UDP 0xDFAC`) for `10–100 m` stagebox ↔ FOH; optional direct `SFP+`/LVDS for `< 2 m` co-located racks.
- **Failover & `GAP-05`:** Unit A mutes offline `B:*` slots without stalling audio; Unit B holds VCXO control voltage and falls back to standalone local state. Reliable ACK/retry and safe-state rules for remote `SCENE_RELAY` (`+48 V`/relays) are tracked in `eco/BACKLOG.md` (`GAP-05`).
