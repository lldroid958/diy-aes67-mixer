# ECO-003: `LVDS-EXP v1.0` I2C DNA EEPROM Manifest & Capability Bits (`GAP-19`)

- **Status:** `ACCEPTED` — freezes the 64-byte `LVDS-EXP v1.0` I2C DNA EEPROM binary layout, capability bits, `rates_mask`, `device_class` enum, and CRC-16/CCITT-FALSE coverage; `GAP-19` remains `OPEN` for physical connector choice (`SYZYGY` vs. `26-pin MDR` vs. `Mini-SAS HD` vs. hybrid), LVDS buffer/ESD BOM, and connector power policy.
- **Date:** 2026-12-25
- **Related Gap:** `GAP-19`
- **Affected Files:** `eco/ECO-003-lvds-expansion-dna-manifest.md` (new), `eco/BACKLOG.md`, `docs/16-open-lvds-expansion-and-devkit.md`, `params/fpga_and_latency.yaml`, `spec/sections/c-fpga-dsp-and-routing.md`, `tools/lvds_dna_eeprom.py`. **No changes to `fpga/golden/`, `fpga/rtl/`, or `fpga/sim/`.**

## 1. Context & Problem Statement
PR `#90` landed `tools/lvds_dna_eeprom.py` and `tools/test_lvds_dna_eeprom.py` implementing the `LVDS-EXP v1.0` out-of-band I2C DNA EEPROM generator and validator described in `docs/16-open-lvds-expansion-and-devkit.md` (§5.3, §7.4). Because the exact 64-byte binary offsets and capability flag bit assignments were not yet frozen in an ECO, `tools/lvds_dna_eeprom.py` carried `# ASSUMPTION:` tags per `AGENTS.md` §4.6.

Before third-party module developers or `CH32H417` I2C discovery firmware consume DNA EEPROM images, the binary layout, field encodings, and CRC coverage must be locked in the single-source-of-truth spec and `params/fpga_and_latency.yaml`.

## 2. Decision / Change
Lock the **`LVDS-EXP v1.0` 64-byte big-endian I2C DNA EEPROM manifest** (`dna_manifest` under `fpga.lvds_expansion` in `params/fpga_and_latency.yaml` and `docs/16` §5.3.1):

1. **64-Byte Big-Endian Binary Layout (`struct >4sBBHHHHIBBBBHH16s20sH`):**
   - `0..3` (`4B`): `magic` = ASCII `"LVDE"` (`0x4C 0x56 0x44 0x45`)
   - `4` (`1B`): `proto_major` (`uint8`, `1` for `LVDS-EXP v1.x`)
   - `5` (`1B`): `proto_minor` (`uint8`)
   - `6..7` (`2B`): `vendor_id` (`uint16` BE; `0xFFF0–0xFFFF` reserved for open DIY/experimental modules)
   - `8..9` (`2B`): `device_id` (`uint16` BE)
   - `10..11` (`2B`): `hw_rev` (`uint16` BE)
   - `12..13` (`2B`): `fw_rev` (`uint16` BE)
   - `14..17` (`4B`): `serial` (`uint32` BE)
   - `18` (`1B`): `device_class` (`uint8`: `0x01` WMAS Baseband, `0x02` Co-Located Mixer Stack (Unit A/B), `0x03` External ADC/DAC Stagebox, `0x04` External DSP/FX Co-Processor, `0x05` Recorder/Analyzer, `0xFF` Custom/Experimental)
   - `19` (`1B`): `ch_tx` (`uint8`, `0..32`)
   - `20` (`1B`): `ch_rx` (`uint8`, `0..32`)
   - `21` (`1B`): `rates_mask` (`uint8`, bit `0` = `48 kHz`, bit `1` = `96 kHz`; bits `7:2` must be `0`; at least one rate bit required)
   - `22..23` (`2B`): `fixed_latency_samples` (`uint16` BE)
   - `24..25` (`2B`): `flags` (`uint16` BE):
     - bit `0` (`0x0001`): `SUPERFRAME_REQ`
     - bit `1` (`0x0002`): `INSERT_CAPABLE`
     - bit `2` (`0x0004`): `CLK_MASTER_CAP`
     - bit `3` (`0x0008`): `CLK_SLAVE_CAP`
     - bit `4` (`0x0010`): `SELF_POWERED`
     - bits `15:5`: reserved (must be `0`)
   - `26..41` (`16B`): `port_label` (printable ASCII `0x20..0x7E`, NUL-padded; all bytes after first NUL must be `0x00`)
   - `42..61` (`20B`): `reserved` (must be `0x00`)
   - `62..63` (`2B`): `crc16` (`uint16` BE) — **CRC-16/CCITT-FALSE** (`poly = 0x1021`, `init = 0xFFFF`, no reflect, `xorout = 0x0000`) over bytes `0..61`, matching `fpga/rtl/lvds_expansion_link.sv`.

2. **Still Open under `GAP-19`:**
   - Physical connector strategy (`SYZYGY` vs. `26-pin MDR` vs. `Mini-SAS HD` vs. hybrid)
   - LVDS buffer/repeater & low-capacitance ESD BOM
   - Connector auxiliary power / eFuse policy

## 3. Verification & Parameter Impact
- [x] `params/fpga_and_latency.yaml` updated (`fpga.lvds_expansion.dna_manifest` added with `status: LOCKED`, `resolved_by: ECO-003`) and `python tools/check_params.py` passes (`PARAMS OK`)
- [x] `python tools/export_json.py` runs cleanly (`build/` untracked)
- [x] `tools/lvds_dna_eeprom.py --self-test` (`LVDS_DNA_EEPROM: PASS`) and `python -m unittest tools/test_lvds_dna_eeprom.py` pass with `# ASSUMPTION:` tags removed
- [x] `docs/16-open-lvds-expansion-and-devkit.md`, `spec/sections/c-fpga-dsp-and-routing.md`, and `eco/BACKLOG.md` updated
