# System Architecture & Routing

## Compute Partitioning
- **CH32H417 (Dual-Core RISC-V: 400 MHz V5F + 160 MHz V3F):**
  - `1 Gbps` RGMII Ethernet (`AES67`, `IEEE 1588 PTPv2`, `UDP 0xDFAC` inter-unit stacking & control).
  - `USB 2.0 High-Speed` (`32×32` UAC2 audio + control/DFU).
  - `SPI1` (`THAT6263` gain chain + `5× 74HC595` relay latches + optional `CS_VCXO_DAC_N` if using SPI DAC), `I2C1` (ADCs, DACs, `I2C` VCXO DAC `DAC8571`/`AD5693R` or `CS2100-CP` fallback), `SPI2` (DSP parameter/meter bridge), and front-panel UI (`ST7789` LCD, encoder, status LEDs).
- **Artix-7 FPGA (Unified DSP & Non-Blocking Crossbar Engine):**
  - Sample-synchronous TDM8/I2S I/O across all local ADCs, DACs, Cue DAC, and `CH32H417` `SAI` links (no `8`-data-line `SAI` cap).
  - Non-blocking crossbar input/output patch (`src_id` / `dst_id` across local analog, stacked Unit B, AES67, USB, and Pre/Post-DSP Inserts).
  - `32` channel strips (gain/digital trim, HPF, `4`-band PEQ, compressor, alignment delay, Insert Send/Return + Bypass).
  - `32` mix buses (pre/post sends, `4`-band PEQ, compressor) → `Main LR/Mono` → `8` `Matrix` buses, plus `SPI2` register/meter bridge to `CH32H417`.
  - See [Artix-7 FPGA DSP & Routing Architecture](11-fpga-dsp-architecture.md) (pre-pivot dual-MCU baseline archived at `v0.1-mcu-baseline`).

## Arbitrary Input-to-Channel & Bus Flow
- Any physical, USB, or AES67 stream channel maps to any mixer channel strip via the Artix-7 FPGA crossbar (`src_id` index).
- Analog source selection automatically pairs UI gain with `THAT6263` gain/relays; AES67 selection switches to digital trim.
- Switching the `4×2` vocal transformer matrix or `-20 dB` front-end pad (`K_LINE`) per song fades affected channels down (`~10–20 ms`), turns `K_48V` OFF and waits for phantom/blocking-cap discharge (`~200–500 ms`) whenever leaving `+48 V` mode, toggles `74HC595` latches over `SPI1` with mutual exclusion, waits `~10–15 ms` for contact settling, applies song preamp gain / `-20 dB` pad / `+48 V` settings, and fades back up.

## Unified Insert Send / Return Patch Matrix
Inserts sit directly on the channel strip signal path and mirror the same Pre/Post-DSP direct-tap capability across **Buses (`1–32`)**, **Main**, and **Matrix** inside the **Artix-7 FPGA**. Rather than hard-coding inserts to a dedicated bus, every **Insert Send** is treated as a standard output destination (`dst_id`) and every **Insert Return** as a standard input source (`src_id`) in the global routing table:

- **Insert Send (`dst_id`):** Any channel, bus (`1–32`), Main, or Matrix insert send feeds a slot on the FPGA TDM8/crossbar fabric (`FPGA` → `CH32H417` `SAI` or local `PCM3168A` DACs), routing out to:
  - Local analog outputs (`Out 1–8` XLR or `Out 9–16` DB25)
  - Stacked `Unit B` analog outputs
  - Any `AES67` multicast TX channel
  - Any `USB` (`32×32` UAC2) TX channel
- **Insert Return (`src_id`):** Any incoming stream from local `TLV320ADC5140` ADCs, stacked `Unit B` inputs, `AES67` RX streams, or `USB` RX channels maps back into the Insert Return buffer inside the FPGA before the strip continues.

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
[NEXT STAGE] (Artix-7 FPGA Ch DSP ──► Bus/Main/Matrix ──► DACs / USB / AES67)
```

### Routing Constraints
1. **`CH32H417` TDM8 Link Capacity:** While the internal FPGA crossbar is non-blocking across all strips and buses, off-chip network/USB inserts consume `1` TX slot (Send) and `1` RX slot (Return) on the `FPGA ↔ CH32H417` `TDM8 × 4` link (`32` channels/direction). `CH32H417` tracks slot allocation dynamically and warns/blocks if all `32` slots are full.
2. **Feedback-Loop Guard:** The router must block patching a strip's **Insert Send** directly back into its own **Insert Return** (or forming a zero-delay digital loop across buses) without an external or network round-trip to prevent instant full-scale feedback.
3. **Sample-Locked Clocking (`PTPv2` + `VCXO/DAC`):** Local analog loops, `Unit B` loops, and `AES67` loops remain sample-locked via the `PTPv2`-disciplined `24.576 MHz` master clock (`VCXO + 16-bit DAC` servo, or `CS2100-CP` `CLK_IN` fallback). For `USB` insert loops, the USB host must lock to the `UAC2` clock feedback endpoint to avoid host clock drift.
4. **Latency Measurement & Alignment (PDC):** Internal FPGA DSP stages have fixed, delay-matched pipeline latencies, while external/network/USB insert round-trip latency can be measured via a user-triggered fabric **"Ping Insert"** and compensated per bus/group (opt-in/capped for low-latency IEMs); see [Artix-7 FPGA DSP & Routing Architecture](11-fpga-dsp-architecture.md#4-insert-ping--automatic-delay-compensation-pdc).

## Stacking & Control
- **Multi-Unit Stacking:** Unit A (master) and Unit B (worker) link over `1 Gbps` Ethernet using `PTPv2` clock sync, `AES67` `L24` RTP audio transport, and `UDP 0xDFAC` control/offload frames. See [Unit A/B Stacking Protocol & Failover](05-stacking-protocol.md) for the full role split, `A:` / `B:` channel namespaces, local relay ownership, and link-loss behavior.
- **Mixing Station Integration:** Controlled via a protocol emulator/bridge layer on Unit A mapping console parameters to the unified DSP parameter state.
