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

## D.4 Control Surface Metadata (`GAP-13` / `ECO-002`)
- **Single Source of Truth:** `params/control_metadata.yaml` (checked by `python3 tools/check_control_metadata.py` → `CONTROL_METADATA OK`, incl. `--self-test` mutation suite) defines every user-facing parameter for `mixer-control`: stable append-only `uint16` + dotted-string IDs (never reused across spec revisions), long/short display names (`≤8`-char encoder short form), units (`dB`, `Hz`, `ms`, `x:1`), linear/log/stepped curves, and user ranges/steps/defaults bounded by the frozen Gate A1 contracts (`biquad_cascade`, `compressor`, `tdm_crossbar_router`) and `params/analog_frontend.yaml`.
- **Encoder Paging (`32` = `8` strips × `4`):** `Input → EQ → Comp Main → Comp Ballistics → Delay/Insert → Routing`; channel EQ bands `1–5` (band `1` powers up as HPF), bus/Main/Matrix bands `1–4`; compressor split into main (`threshold/ratio/knee/makeup`) and ballistics (`attack/release/rms_ms`, `peak`/`rms` detector).
- **Meters & Readouts:** compressor GR meter (`Q9.15` dB telemetry), latched per-block `sat_flag` clip lamp, selectable level taps (`post_adc` / `post_strip` / `insert_return` / `bus_post_sum`), and the user-triggered **"Ping Insert"** latency readout (`1`-sample fabric resolution: `20.8 µs` @ `48 kHz` / `10.4 µs` @ `96 kHz`; `wmas-spec` control-plane alignment still pending).
- **Analog Front-End Labels:** preamp gain user range/step `PENDING_DECISION` (`GAP-06`; `THAT6263` `-8…+34 dB` / `3 dB` provisional only, `+1 dB` line-mode default), `-20 dB` pad (`K_LINE` — a pad, **not** a preamp bypass; no bypass control exists), `+48 V` (`K_48V`, hardware-interlocked off when padded), Ch `1–4` `4×2` vocal transformer select (`K_XFMR_A/B`). The switching UI state machine (fade `10–20 ms` → discharge `200–500 ms` → relay settle `10–15 ms`) is `PENDING_MEASUREMENT`; remote `B:` relay/`+48 V` states display `UNCONFIRMED` until `GAP-05` ACK/safe-state semantics land.
- **Naming, Colors & Badges:** user-editable `src_id`/`dst_id` names (`≤12` ASCII chars, `A:`/`B:` default namespaces per D.3, `8`-color RGB888 palette) stored per **unit** (non-volatile, not scene-recalled; Unit B owns `B:*` labels); processing-location badges `FPGA` / `HOST` (`GAP-11`) / `EXT`. Non-user-facing: `halfband_fir` (`static_frozen_prototype`) and the fixed crossbar `ramp_ms: 2.0` / `4`-sample watchdog ramp. `GAP-13` stays `OPEN` until `GAP-05`/`GAP-06` close.
