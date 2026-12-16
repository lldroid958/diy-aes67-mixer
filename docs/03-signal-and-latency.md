# Signal Layers & Latency Budget (`48 kHz`)

At `48 kHz`, `1 sample ≈ 0.0208 ms`. Estimates assume a `12`–`24` sample (`0.25–0.50 ms`) DSP/DMA frame and `1 ms` (`48`-sample) AES67 packet time (`ptime`).

| Layer | Chips | Role | Est. Latency @ `48 kHz` |
|---|---|---|---|
| **1. Analog Front-End** | `74HC595`, `G6K-2F-Y`, Mu-metal transformers, `THAT6263`, `OPA1679` | Phantom gating, line bypass, `4×2` vocal transformer matrix, preamp/line buffer | `~0.00 ms` |
| **2. ADC & Clock Sync** | `4× TLV320ADC5140`, `CS2100-CP`, `CDCLVC1108` | 24-bit ΔΣ conversion & decimation, synchronous `24.576 MHz` / `48 kHz` clock | `~0.10 – 0.35 ms` |
| **3. Channel DSP** | `RP2354 #1` (`PIO0–2`, `DMA`, SRAM) | Input patch, gain/trim, HPF, PEQ, comp, per-channel delay; direct & inter-RP TDM8 | `~0.25 – 0.50 ms` |
| **4. Bus / Main / Matrix** | `RP2354 #2` (`PIO0–2`, `DMA`, SRAM) | 32 buses → Main → Matrix summing & processing | `~0.25 – 0.50 ms` |
| **5A. Local Analog Out** | `2× PCM3168A`, `OPA1679`, mute relays (`PCM5102A` + `TPA6120A2` cue) | DAC interpolation + balanced line output (`Out 1–8` XLR, `Out 9–16` DB25 IEM) | `~0.60 – 1.15 ms` cumulative from ADC |
| **5B. AES67 / Dante Out** | `CH32H417`, `RTL8211F` or `DP83867IR`, switch, Dante RX | `SAI` TDM8 DMA (`0.25–0.50 ms`) + `1 ms` `L24` RTP packet + `~0.02 ms` RGMII/switch + Dante RX buffer (`~2.0 ms` typical) | `~1.27 – 1.52 ms` wire out; `~3.3 – 3.5 ms` end-to-end |
