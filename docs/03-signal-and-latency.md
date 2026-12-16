# Signal Layers & Latency Budget (`48 kHz`)

## End-to-End Signal Layer Map

```text
[12× Front XLR/TRS]   [4× Rear DB25 Vocal In]
         │                       │
         │                [4×2 Mu-Metal Xfmr]
         └───────────┬───────────┘
                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ LAYER 1: Analog Front-End                                               │
│  74HC595 + G6K-2F-Y (-20 dB Pad / +48 V) ──► THAT6263 (preamp/ADC drv)  │
└─────────────────────────────────────────────────────────────────────────┘
                     │
                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ LAYER 2: ADC & Clock Sync                                               │
│  4× TLV320ADC5140 (2× TDM8) ◄── 24.576 MHz VCXO+DAC + CDCLVC1108        │
└─────────────────────────────────────────────────────────────────────────┘
                     │  PIO0 TDM8 (12.288 MHz BCLK / 48 kHz FSYNC)
                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ LAYER 3: Channel DSP (RP2354 #1 — PIO0–2, DMA, SRAM)                    │
│  Input Patch (src_id: Local ADC / Unit B / AES67 / USB)                 │
│   ──► Trim/HPF/PEQ/Comp/Delay                                           │
│   ──► [INSERT LOOP: Send (dst_id) ◄──► Return (src_id) + Bypass]        │
└─────────────────────────────────────────────────────────────────────────┘
                     │  PIO2 TDM8 (RP1 → RP2)
                     ▼
┌─────────────────────────────────────────────────────────────────────────┐
│ LAYER 4: Bus / Main / Matrix (RP2354 #2 — PIO0–2, DMA, SRAM)            │
│  32 Buses ──► Main LR/Mono ──► Matrix                                   │
│   ──► [INSERT LOOP: Pre/Post Send (dst_id) ◄──► Return (src_id)+Bypass]│
└──────────────┬───────────────────────────────────────────┬──────────────┘
               │  PIO1 TDM8 / I2S                          │  PIO2 TDM8 (RP2 → CH32)
               ▼                                           ▼
┌──────────────────────────────┐         ┌────────────────────────────────┐
│ LAYER 5A: Local Analog Out   │         │ LAYER 5B: AES67 / Dante / USB  │
│  2× PCM3168A + OPA1679       │         │  CH32H417 SAI TDM8 (DTCM)      │
│   ├── Out 1–8  (Rear XLR)    │         │   ├── L24 RTP + PTPv2 (1 Gbps) │
│   └── Out 9–16 (DB25 IEM)    │         │   │    ──► DP83867IR / RTL8211F│
│  PCM5102A + TPA6120A2 (Cue)  │         │   │    ──► Switch / Dante RX   │
└──────────────────────────────┘         │   └── USB 2.0 HS (32×32 UAC2)  │
                                         └────────────────────────────────┘
```

## `48 kHz` Latency Budget

At `48 kHz`, `1 sample ≈ 0.0208 ms`. Estimates assume a `12`–`24` sample (`0.25–0.50 ms`) DSP/DMA frame and `1 ms` (`48`-sample) AES67 packet time (`ptime`).

| Layer | Chips | Role | Est. Latency @ `48 kHz` |
|---|---|---|---|
| **1. Analog Front-End** | `74HC595`, `G6K-2F-Y`, Mu-metal transformers, `THAT6263` | Phantom gating, `-20 dB` front-end pad (`K_LINE`), `4×2` vocal transformer matrix, preamp/ADC driver | `~0.00 ms` |
| **2. ADC & Clock Sync** | `4× TLV320ADC5140`, `24.576 MHz` `VCXO + DAC` (or `CS2100-CP`), `CDCLVC1108` | 24-bit ΔΣ conversion & decimation, synchronous `24.576 MHz` / `48 kHz` clock | `~0.10 – 0.35 ms` |
| **3. Channel DSP** | `RP2354 #1` (`PIO0–2`, `DMA`, SRAM) | Input patch, gain/trim, HPF, PEQ, comp, per-channel delay, Insert Send/Return + Bypass | `~0.25 – 0.50 ms` |
| **4. Bus / Main / Matrix** | `RP2354 #2` (`PIO0–2`, `DMA`, SRAM) | 32 buses → Main → Matrix summing, processing, Insert Send/Return + Bypass | `~0.25 – 0.50 ms` |
| **5A. Local Analog Out** | `2× PCM3168A`, `OPA1679`, mute relays (`PCM5102A` + `TPA6120A2` cue) | DAC interpolation + balanced line output (`Out 1–8` XLR, `Out 9–16` DB25 IEM) | `~0.60 – 1.15 ms` cumulative from ADC |
| **5B. AES67 / Dante Out** | `CH32H417`, `RTL8211F` or `DP83867IR`, switch, Dante RX | `SAI` TDM8 DMA (`0.25–0.50 ms`) + `1 ms` `L24` RTP packet + `~0.02 ms` RGMII/switch + Dante RX buffer (`~2.0 ms` typical) | `~1.27 – 1.52 ms` wire out; `~3.3 – 3.5 ms` end-to-end |

> [!NOTE]
> These latency estimates assume the `48 kHz` frame fits within the DSP cycle budget. At the full `32`-strip / `32`-bus / `8`-matrix spec, `150 MHz` `RP2354 #2` is `130–210%` of usable cycles, and `550 MHz` `STM32H723` DSP #2 is estimated at `~71–114%` pending Nucleo benchmark verification; see [DSP Compute Budget & Benchmark Gate](07-dsp-compute-and-benchmark-gate.md).
