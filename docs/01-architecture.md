# System Architecture & Routing

## Compute Partitioning
- **CH32H417 (Dual-Core RISC-V: 400 MHz V5F + 160 MHz V3F):**
  - `1 Gbps` RGMII Ethernet (`AES67`, `IEEE 1588 PTPv2`, `UDP 0xDFAC` inter-unit stacking & control).
  - `USB 2.0 High-Speed` (`32×32` UAC2 audio + control/DFU).
  - `SPI1` (`THAT6263` gain chain + `5× 74HC595` relay latches + optional `CS_VCXO_DAC_N` if using SPI DAC), `I2C1` (ADCs, DACs, `I2C` VCXO DAC `DAC8571`/`AD5693R` or `CS2100-CP` fallback), `SPI2` (DSP parameter/meter bridge), and front-panel UI (`ST7789` LCD, encoder, status LEDs).
- **RP2354 #1 (Channel Strip DSP — Baseline, Pending Benchmark Gate):**
  - Input source patch (local analog, stacked Unit B analog, AES67/USB streams).
  - Per-channel gain/digital trim, HPF, PEQ, compressor, and alignment delay.
  - Direct pre/post taps to `CH32H417` and processed channel streams to `RP2354 #2`.
- **RP2354 #2 (Bus, Main & Matrix Engine — Baseline, Pending Benchmark Gate):**
  - `32` mix buses (pre/post sends) → `Main LR/Mono` → `Matrix` buses.
  - Output patch to local DACs (`PCM3168A #1 & #2`), cue DAC (`PCM5102A`), and `CH32H417` TX streams.

> [!NOTE]
> Cycle-budget analysis shows the `150 MHz` `RP2354` pair does not fit the full `32`-strip / `32`-bus / `8`-matrix `@ 48 kHz` spec. Dual `STM32H723` (`550 MHz`) and `SAI`/TDM data-line constraints are under a mandatory Nucleo benchmark gate before hardware lock-in; see [DSP Compute Budget & Benchmark Gate](07-dsp-compute-and-benchmark-gate.md).

## Arbitrary Input-to-Channel & Bus Flow
- Any physical or AES67 stream channel maps to any mixer channel strip via a `src_id` index in `RP2354 #1`.
- Analog source selection automatically pairs UI gain with `THAT6263` gain/relays; AES67 selection switches to digital trim.
- Switching the `4×2` vocal transformer matrix or `-20 dB` front-end pad (`K_LINE`) per song fades affected channels down (`~10–20 ms`), turns `K_48V` OFF and waits for phantom/blocking-cap discharge (`~200–500 ms`) whenever leaving `+48 V` mode, toggles `74HC595` latches over `SPI1` with mutual exclusion, waits `~10–15 ms` for contact settling, applies song preamp gain / `-20 dB` pad / `+48 V` settings, and fades back up.

## Unified Insert Send / Return Patch Matrix
Inserts sit directly on the channel strip signal path (`RP2354 #1`) and mirror the same Pre/Post-DSP direct-tap capability across **Buses (`1–32`)**, **Main**, and **Matrix** (`RP2354 #2`). Rather than hard-coding inserts to a dedicated bus, every **Insert Send** is treated as a standard output destination (`dst_id`) and every **Insert Return** as a standard input source (`src_id`) in the global routing table:

- **Insert Send (`dst_id`):** Any channel, bus (`1–32`), Main, or Matrix insert send feeds a slot on the `TDM8` links (`RP2354 #1` / `RP2354 #2` → `CH32H417` `SAI` or local `PCM3168A` DACs), routing out to:
  - Local analog outputs (`Out 1–8` XLR or `Out 9–16` DB25)
  - Stacked `Unit B` analog outputs
  - Any `AES67` multicast TX channel
  - Any `USB` (`32×32` UAC2) TX channel
- **Insert Return (`src_id`):** Any incoming stream from local `TLV320ADC5140` ADCs, stacked `Unit B` inputs, `AES67` RX streams, or `USB` RX channels maps back into the Insert Return buffer on `RP2354 #1` or `RP2354 #2` before the strip continues.

```text
[INPUT SOURCE PATCH] (Local ADC / Stacked Unit B / AES67 / USB)
        │
        ▼
┌───────────────────────────────────────────────────────────┐
│ INSERT LOOP (Pre/Post-DSP / Bus / Main / Matrix)          │
│   ├──► [INSERT SEND] ──► USB / AES67 / External Loop Out  │
│   │                         │                             │
│   │                   (External / Network                 │
│   │                    Processor Returns)                 │
│   │                         ▼                             │
│   └──► [INSERT RETURN] ◄─ USB / AES67 / External Loop In  │
│            │                                              │
│            └── [BYPASS SWITCH: Active vs. Direct Thru]    │
└───────────────────────────────────────────────────────────┘
        │
        ▼
[NEXT STAGE] (RP2354 #1 Ch DSP ──► RP2354 #2 Bus/Main/Matrix ──► DACs / USB / AES67)
```

### Firmware Constraints for Insert Routing
1. **TDM8 & Concurrent Insert Limit:** Each `TDM8 × 4` link between `RP2354 #1`, `RP2354 #2`, and `CH32H417` carries `32` channels in each direction. An active off-chip insert consumes `1` TX slot (Send) and `1` RX slot (Return) on its `TDM8` link, so `CH32H417` tracks slot allocation dynamically and warns/blocks if all `32` slots on a link are full.
2. **Feedback-Loop Guard:** The router must block patching a strip's **Insert Send** directly back into its own **Insert Return** (or forming a zero-delay digital loop across buses) without an external or network round-trip to prevent instant full-scale feedback.
3. **Sample-Locked Clocking (`PTPv2` + `VCXO/DAC`):** Local analog loops, `Unit B` loops, and `AES67` loops remain sample-locked via the `PTPv2`-disciplined `24.576 MHz` master clock (`VCXO + 16-bit DAC` servo, or `CS2100-CP` `CLK_IN` fallback). For `USB` insert loops, the USB host must lock to the `UAC2` clock feedback endpoint to avoid host clock drift.

## Stacking & Control
- **Multi-Unit Stacking:** Unit A (master) and Unit B (worker) link over `1 Gbps` Ethernet using `PTPv2` clock sync, `AES67` `L24` RTP audio transport, and `UDP 0xDFAC` control/offload frames. See [Unit A/B Stacking Protocol & Failover](05-stacking-protocol.md) for the full role split, `A:` / `B:` channel namespaces, local relay ownership, and link-loss behavior.
- **Mixing Station Integration:** Controlled via a protocol emulator/bridge layer on Unit A mapping console parameters to the unified DSP parameter state.
