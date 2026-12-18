# GATE-B1 — `<module>` Hardware Pattern-RAM Capture Report

- **Board:** Digilent Nexys Video (`XC7A200T-1SBG484C`), `openFPGALoader -b nexysVideo` (`ECO-001`)
- **Constraints:** `fpga/constraints/nexys_video_gate_b1.xdc`
- **Module / Sample Rate:** `PENDING` (`48000 Hz` / `96000 Hz`)
- **Oracle:** `fpga/golden/<module>/` (bit-exact `0` mismatches required, `docs/13` Tier-1)
- **Date:** `PENDING`

## 1. JTAG & Bitstream Load
- `openFPGALoader -b nexysVideo --detect`: `PENDING` (IDCODE)
- Vivado post-route timing (`WNS` @ `98.304 MHz` / `147.456 MHz`): `PENDING_MEASUREMENT`
- Utilization (`LUT` / `FF` / `DSP48E1` / `BRAM36`): `PENDING_MEASUREMENT`

## 2. Pattern-RAM Capture vs. Golden (`0` Tolerance)
- Vector count: `PENDING`
- Bit mismatches vs. golden: `PENDING` (gate: `0`)
- Declared sample-index latency: `PENDING`

## 3. Disposition
- **Gate B1:** `PENDING`
