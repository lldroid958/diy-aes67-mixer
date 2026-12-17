# Open 1U DSP Mixer & Audio Interface

An open-source **1U rackmount** (`~1.0 kg` target core / `~3.2 kg` populated rack build) digital mixer and audio interface with **16 analog inputs**, **16 balanced analog outputs**, **AES67 / PTP / USB audio**, **Mixing Station** control compatibility, and **multi-unit stacking** (`Unit A` master + `Unit B` worker over `1 Gbps` Ethernet).

Paired with a companion **1U passive patchbay** for wireless receivers, in-ear monitor (IEM) transmitters, and 4 transformer-routable vocal channels.

## Key Features
- **Arbitrary Routing:** Patch any physical, USB, or AES67 input to any mixer channel strip via the **Artix-7 FPGA** non-blocking TDM/crossbar router; route **Channel → Bus (32) → Main → Matrix**, plus Pre/Post-DSP Insert Send/Return loops and flexible output patching.
- **Analog Front-End:** `THAT6263` preamps (or `THAT1580`/`PGA2500` per [Headroom & Clock Servo](docs/08-analog-headroom-and-clock-servo.md)), relay-switched `-20 dB` front-end input pads (`K_LINE`) with hardware/software `+48 V` safety interlocks, and a **`4×2` relay matrix** routing 4 rear Tascam DB25 wireless vocal inputs through **2 Mu-metal shielded transformers**.
- **2U Rack Split:**
  - **1U Main Unit:** `12×` front XLR/TRS combo jacks, `1/4"` headphone cue jack (`PCM5102A` + `TPA6120A2`), `ST7789` LCD + push-encoder; rear `1×` DB25 input (4 vocal channels), `8×` male XLR outputs, `1×` DB25 output (8 IEM channels), `2×` RJ45/EtherCON (`1 Gbps`), `USB-C`, and `IEC C14` mains inlet.
  - **1U Patchbay:** Wireless receiver outputs, half-normalled IEM transmitter inputs (`Out 9–16`), DB25 links to the 4 transformer-routable inputs, and 4 spare front pass-through jacks.
- **Deterministic Clocking:** PTP-disciplined **`24.576 MHz` VCXO + 16-bit DAC servo** (or `CS2100-CP` `CLK_IN` fallback) + `CDCLVC1108` fanout buffer (`24.576 MHz` master clock, synchronous TDM8 at `48 kHz` with `96 kHz` FPGA headroom).

## Documentation
- [Architecture & Routing](docs/01-architecture.md)
- [Pinout, Clocks & Buses](docs/02-pinout-and-clocks.md)
- [Signal Layers & Latency](docs/03-signal-and-latency.md)
- [Chips, SDKs & Libraries](docs/04-sdks-and-chips.md)
- [Unit A/B Stacking Protocol & Failover](docs/05-stacking-protocol.md)
- [Gigabit Ethernet & AES67 Bring-Up](docs/06-gigabit-aes67-bringup.md)
- [DSP Compute Budget & Benchmark Gate](docs/07-dsp-compute-and-benchmark-gate.md)
- [Analog Headroom, Clock Servo & Stacking TODO](docs/08-analog-headroom-and-clock-servo.md)
- [Verification & Acceptance Plan](docs/09-verification-plan.md)
- [STM32H723 Pre-Benchmark Cycle & Memory Model](docs/10-stm32h7-pre-bench-model.md)
- [Artix-7 FPGA DSP & Routing Architecture](docs/11-fpga-dsp-architecture.md)
- [Artix-7 Chip, Dev Board & AES67 Stack Selection](docs/12-fpga-chip-and-board-selection.md)
- [FPGA DSP RTL Acceptance Standards](docs/13-fpga-dsp-rtl-acceptance-standards.md)
