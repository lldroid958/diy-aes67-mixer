# System Architecture & Routing

## Compute Partitioning
- **CH32H417 (Dual-Core RISC-V: 400 MHz V5F + 160 MHz V3F):**
  - `1 Gbps` RGMII Ethernet (`AES67`, `IEEE 1588 PTPv2`, `UDP 0xDFAC` inter-unit stacking & control).
  - `USB 2.0 High-Speed` (`32×32` UAC2 audio + control/DFU).
  - `SPI1` (`THAT6263` gain chain + `5× 74HC595` relay latches), `I2C1` (ADCs, DACs, `CS2100-CP`), `SPI2` (DSP parameter/meter bridge), and front-panel UI (`ST7789` LCD, encoder, status LEDs).
- **RP2354 #1 (Channel Strip DSP):**
  - Input source patch (local analog, stacked Unit B analog, AES67/USB streams).
  - Per-channel gain/digital trim, HPF, PEQ, compressor, and alignment delay.
  - Direct pre/post taps to `CH32H417` and processed channel streams to `RP2354 #2`.
- **RP2354 #2 (Bus, Main & Matrix Engine):**
  - `32` mix buses (pre/post sends) → `Main LR/Mono` → `Matrix` buses.
  - Output patch to local DACs (`PCM3168A #1 & #2`), cue DAC (`PCM5102A`), and `CH32H417` TX streams.

## Arbitrary Input-to-Channel & Bus Flow
- Any physical or AES67 stream channel maps to any mixer channel strip via a `src_id` index in `RP2354 #1`.
- Analog source selection automatically pairs UI gain with `THAT6263` gain/relays; AES67 selection switches to digital trim.
- Switching the `4×2` vocal transformer matrix per song fades affected channels down (`~10–20 ms`), toggles `74HC595` latches over `SPI1` with mutual exclusion, waits `~10–15 ms` for contact settling, applies song gain/bypass/phantom settings, and fades back up.

## Stacking & Control
- **Multi-Unit Stacking:** Unit A (master) and Unit B (worker) link over `1 Gbps` Ethernet using `PTPv2` clock sync, `AES67` `L24` RTP audio transport, and `UDP 0xDFAC` control/offload frames. See [Unit A/B Stacking Protocol & Failover](05-stacking-protocol.md) for the full role split, `A:` / `B:` channel namespaces, local relay ownership, and link-loss behavior.
- **Mixing Station Integration:** Controlled via a protocol emulator/bridge layer on Unit A mapping console parameters to the unified DSP parameter state.
