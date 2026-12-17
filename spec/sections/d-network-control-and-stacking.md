# Section D — Control Host (`CH32H417`), AES67 Network & Stacking

*(Detailed notes: `docs/05-stacking-protocol.md`, `docs/06-gigabit-aes67-bringup.md`, `docs/12-fpga-chip-and-board-selection.md`.)*

## D.1 `CH32H417` Control & Safety Host
- **Soft-Real-Time Console Host:** Owns `USB 2.0 HS` (`32×32` UAC2 ↔ FPGA `SAI` TDM8), Mixing Station bridge, `ST7789` LCD + push-encoder UI, `I2C1` converter init, safety-critical `SPI1` (`THAT6263`/`THAT1580` gain + `5× 74HC595` relays & `+48 V` discharge sequencing), and `SPI2` parameter/meter bridge to the FPGA.
- **Atomic FPGA Execution:** `CH32H417` pushes high-level parameter updates over `SPI2`; the Artix-7 FPGA commits double-buffered coefficients and mute-fade ramps atomically at `AUDIO_FSYNC`.

## D.2 `1 Gbps` AES67 / `PTPv2` Ownership (`GAP-01` & `GAP-03`)
- **Option A (`CH32H417` AES67):** `CH32H417QEU6` (QFN128) + external `1 Gbps` RGMII PHY (`DP83867IR` / `RTL8211F` / `LAN8840`) running `lwIP` (`LWIP_IGMP = 1`), `PTPv2` (`UDP 319/320`), `L24` RTP (`1 ms` `ptime`), and `SAP/SDP` (`239.255.255.255:9875`).
- **Option B (Artix-7 FPGA AES67):** `alexforencich/verilog-ethernet` + `malarisch/AES67` RTL data-plane in FPGA, offloading `SAP/SDP` and Mixing Station to `CH32H417` over `SPI2` (no soft-core BRAM bloat); `CH32H417`'s internal `10/100M` PHY can serve as a dedicated control port.
- **Alternative (`Zynq-7000` `XC7Z020` `CLG484`):** Dual Cortex-A9 PS hardware `IEEE 1588` GEM MACs running Linux `ptp4l` + `aes67-linux-daemon` alongside `4` PL `2.5 V` HR banks.

## D.3 Multi-Unit Stacking (`Unit A` Master + `Unit B` Worker)
- **Namespaces:** `A:In 1–16` / `B:In 1–16`, `A:Out 1–16` / `B:Out 1–16`, `A:Bus 1–32` / `B:Bus 1–32`, `A:Main` / `A:Matrix 1–8`.
- **Transport:** `1 Gbps` Ethernet (`AES67` + `PTPv2` + `UDP 0xDFAC`) for `10–100 m` stagebox ↔ FOH; optional direct `SFP+`/LVDS for `< 2 m` co-located racks.
- **Failover & `GAP-05`:** Unit A mutes offline `B:*` slots without stalling audio; Unit B holds VCXO control voltage and falls back to standalone local state. Reliable ACK/retry and safe-state rules for remote `SCENE_RELAY` (`+48 V`/relays) are tracked in `eco/BACKLOG.md` (`GAP-05`).
