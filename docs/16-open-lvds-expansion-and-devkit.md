# 16 — Open Third-Party LVDS Expansion Ports & Development Kit

> **Status:** `PENDING_DECISION` (`GAP-19`) — Preserves all locked `ECO-001` Artix-7 I/O bank allocations (`Bank 34` and `Bank 16`, both `2.5 V` `LVDS_25`) while extending **all external LVDS ports** to third-party hardware builders via a published open protocol, connector-side hardware protection, and an official Development Kit.

---

## 1. Architectural Mandate

**All LVDS expansion ports on `diy-aes67-mixer` shall be open and available to third-party developers, backed by a dedicated Development Kit.**

Rather than treating the Artix-7 LVDS banks (`Bank 34` and `Bank 16`) as private, raw-pinout buses reserved solely for first-party WMAS baseband or `Unit A ↔ Unit B` rack stacking:

1. **Unified Open Expansion Surface:** First-party **WMAS Baseband** (`Bank 34`) and **co-located `Unit A ↔ Unit B` stacking** (`Bank 16`) operate as standard **device profiles** on the exact same open, documented LVDS expansion specification available to third-party modules (recorders, external converters, custom DSP accelerators, wireless base stations, test instruments, etc.).
2. **Protocol-First Contract (Never Raw FPGA Pinout):** Third parties build against a **published, versioned wire protocol** (clocking, framing, superframe sync, capability versioning, and Device ID discovery) rather than raw Artix-7 pin coordinates.
3. **Protected Electrical Boundary at Every Connector:** Every external LVDS port places dedicated **LVDS buffers/repeaters** and **low-capacitance ESD protection** at the connector so future FPGA migrations (`XC7A100T` → `XC7A200T` → alternative vendor such as Lattice `ECP5`) never break third-party hardware, and a miswired or ESD-stressed plug-in cannot easily damage the FPGA.
4. **Open Development Kit:** Provide open-licensed specifications, reference KiCad hardware breakout/loopback boards, vendor-neutral endpoint HDL, and a `cocotb`/`Verilator` compliance testbench so third parties can develop and verify modules independently.

---

## 2. Industry Precedent & Design Lessons

Exposing high-speed LVDS ports for third-party ecosystems is well-precedented in test instrumentation and modular FPGA hardware (though uncommon in consumer gear):

### 2.1 Finished Instruments Outputting LVDS Data
- **Keysight `N9040B` / `N9030B`:** Third-party recorders attach directly to the instrument's 32-bit LVDS output ([recorder listing](https://pr.mono.ipros.com/en/mish/product/detail/2001509025)).
- **Tektronix `RSA7100B`:** Streams IQ data over LVDS alongside 40 GbE ([datasheet](https://www.tektronix.com/en/datasheet/rsa7100b-rsa7100b-spectrum-analyzer-datasheet)).
- **Rohde & Schwarz:** Defines its own digital I/Q standard over LVDS on a **26-pin MDR** connector ([IQR datasheet](https://scdn.rohde-schwarz.com/ur/pws/dl_downloads/dl_common_library/dl_brochures_and_datasheets/pdf_1/IQR_dat-sw_en_5214-4394-22_v1300.pdf)); the `AFQ100A` manual explicitly documents bit mapping across the link ([manual page](https://www.manualslib.com/manual/1252864/RAnds-Afq100a.html?page=368)).
- *(Note: How much of Keysight's or Tektronix's wire protocol is fully public was not confirmed in this survey.)*

### 2.2 FPGA I/O Ecosystems Built for Third Parties
- **NI FlexRIO:** Exposes up to `66` LVDS pairs at up to `1 Gbps` ([overview](https://www.ni.com/en/shop/electronic-test-instrumentation/flexrio/what-is-flexrio/advantages-of-using-flexrio-module-development-kits-to-design-custom-instruments.html)) supporting third-party adapter modules ([components](https://www.ni.com/en/shop/electronic-test-instrumentation/flexrio/what-is-flexrio/components-of-a-flexrio-system-with-modular-i-o.html)). However, its Adapter Module Development Kit carries a commercial license agreement, making it documented rather than truly open ([kit](https://www.ni.com/en/shop/electronic-test-instrumentation/flexrio/what-is-flexrio/ni-flexrio-adapter-module-development-kit.html)).
- **SYZYGY (Opal Kelly):** An **open, free-to-license** standard for FPGA peripherals with standardized signaling, `I2C` DNA identification EEPROM, and SmartVIO power negotiation ([announcement](https://www.prweb.com/releases/2017/08/prweb14597311.htm)), offering a strong off-the-shelf alternative to inventing a board-to-board connector.

### 2.3 Core Rules Derived for `diy-aes67-mixer`
1. **Publish a protocol, not a raw FPGA pinout:** Define clocking, framing, versioning, and Device ID explicitly so the mixer's internal FPGA silicon can evolve freely.
2. **Buffer and ESD-protect every external LVDS port:** Isolate the Artix-7 HR bank from external cables and third-party modules.
3. **Keep the Development Kit genuinely open-licensed:** Avoid FlexRIO-style restricted kit agreements; align with `diy-aes67-mixer`'s open-source hardware/gateware model.

---

## 3. LVDS Port Inventory (Preserving `ECO-001` Locked Banks)

`ECO-001` locked the `FGG484`/`FBG484` HR bank map (`params/fpga_and_latency.yaml`). Both `2.5 V` `LVDS_25` banks are exposed as open, third-party-capable expansion ports:

| Logical Port | Artix-7 Bank (`ECO-001`) | $V_{CCO}$ / Standard | Bank Capacity | Baseline Allocation | Supported Roles |
|---|---|---|---|---|---|
| **LVDS Port 1** | **Bank 34** | `2.5 V` (`LVDS_25`, `DIFF_TERM = TRUE`) | `24` diff pairs (`50` I/Os) | `4×` TX + `4×` RX + `TX_CLK` + `RX_CLK` = `10` pairs (`14` pairs spare for sync/control/width expansion) | First-party **WMAS Baseband** (`48/96 kHz` synchronous IEM/mic link) **or** any compliant 3rd-party module |
| **LVDS Port 2** | **Bank 16** | `2.5 V` (`LVDS_25`, `DIFF_TERM = TRUE`) | `24` diff pairs (`50` I/Os) | Symmetric `10`-pair baseline (`4×` TX + `4×` RX + `TX_CLK` + `RX_CLK`) + sync/spare pairs | First-party **co-located `Unit A ↔ Unit B` stacking** (`< 2 m`) **or** any compliant 3rd-party module |

- **Zero Conflict with `ECO-001`:** Banks `14`/`15` (dual RGMII PHYs), Bank `35` (`3.3 V` codecs, `CH32H417`, `PCIE_PERST_N`), and Bank `216` (`GTP` PCIe Gen2 ×1 `GAP-11` + `3` spare GTP lanes) remain untouched.
- **Crossbar Integration:** Both LVDS ports map into the Artix-7 non-blocking `tdm_crossbar_router` (`src_id` / `dst_id`) identically to local analog, `AES67`, and `USB` ports, including Pre/Post-DSP Insert Send/Return loops and automatic delay compensation (`PDC` / Insert Ping).

---

## 4. Connector-Side Hardware Protection & Electrical Isolation (Mandatory)

No external LVDS connector pin may wire directly to an Artix-7 ball. Every external LVDS port must implement the following hardware boundary:

```text
[Artix-7 Bank 34 / 16]      [On-Board Isolation Boundary]               [External Port]
  LVDS_25 (2.5 V)  ──────►  LVDS Buffer / Repeater  ──►  Low-C ESD  ──►  Connector (Port 1 / 2)
  MRCC/SRCC RX_CLK ◄──────  (100 Ω diff term +          (≤ 0.5 pF/line   + Shield / Chassis GND
  Sideband I2C/IRQ ◄─────►   fail-safe + OE gate)        IEC 61000-4-2)  + PRSNT_N / ID EEPROM
```

1. **External LVDS Buffers / Repeaters (`PENDING_DECISION` — `GAP-19`):**
   - Place dedicated LVDS line drivers/receivers or high-speed differential repeaters (e.g., `TI DS90LV047A`/`DS90LV048A`, `SN65LVDS386`/`387`, or `DS25BRxxx`-class redrivers depending on final per-lane bit rate) adjacent to each connector.
   - **Why:**
     - Decouples external ANSI/TIA/EIA-644 LVDS electrical signaling (`1.2 V` common-mode, `±350 mV` differential) from Artix-7 `LVDS_25` bank voltage constraints, preserving 100% third-party electrical compatibility across future FPGA swaps.
     - Provides hardware output-enable (`OE`) gating so TX pairs remain tri-stated/quiet until module presence (`PRSNT_N`) and protocol version validation pass.
     - Provides receiver **open/short/terminated fail-safe** so an unplugged or unpowered cable resolves cleanly to a defined logic level instead of oscillating into the FPGA clock tree.
2. **Low-Capacitance ESD / TVS Protection:**
   - Place ultra-low-capacitance (`≤ 0.5 pF` per line) bidirectional ESD arrays (e.g., `TPD4E05U06`, `RClamp0524P`, or equivalent `IEC 61000-4-2` contact/air-rated arrays) directly at the connector pins, routed with flow-through differential impedance matching (`100 Ω ±10%`).
3. **Sideband & Fault Isolation:**
   - Protect low-speed sideband lines (`I2C` DNA/ID bus, `PRSNT_N`, `FAULT_N`/`IRQ_N`, `RESET_N`) with series current-limiting resistors, ESD diodes, and open-drain level-shifting/buffering (e.g., `TCA9517` / `PCA9517` or `I2C` mux such as `TCA9543A`) so a shorted third-party board cannot lock up the mixer's main `CH32H417` `I2C1` converter bus.
4. **Power Policy (Open Choice in `GAP-19`):**
   - **Default Safe Rule:** Either **no bulk power** is carried on cabled external LVDS ports (self-powered third-party devices only, zero back-powering risk), **or** any auxiliary rail (e.g., for internal SYZYGY mezzanine cards or low-power ID EEPROM pull-ups) is gated by a current-limited **eFuse / load switch** with fault reporting to `CH32H417` and reverse-current blocking.

---

## 5. Published Open LVDS Wire Protocol

Instead of exposing a raw pinout, all LVDS ports speak a **public, versioned synchronous audio + control protocol** (`LVDS-EXP v1.x`, exact bit-level frame table frozen before `GAP-19` closes):

### 5.1 Clocking & Superframe Sync
- **Source-Synchronous Data Links:** Each port forwards `TX_CLK` (driven via `OSERDESE2` from the mixer's `24.576 MHz` PTP-disciplined VCXO `MMCM` domain) alongside `4×` TX data lanes, and receives `RX_CLK` (captured via localized `MRCC`/`SRCC` `BUFIO + BUFR` + `ISERDESE2` into an async FIFO) alongside `4×` RX data lanes.
- **Audio Sample Rates:** Supports synchronous **`48 kHz`** (bring-up baseline) and **`96 kHz`** (dimensioning rate) without ASRC.
- **Coherent Superframe Strobe (`GAP-07` alignment):** Exposes the **`2 kHz` (`500 µs`) `SUPERFRAME_SYNC`** strobe (`params/clocking.yaml`: `superframe_hz: 2000`, `48` samples @ `96 kHz`, `24` samples @ `48 kHz`) and optional reference clock sync so WMAS base stations (`40.000 MHz` RF via external jitter cleaner) and multi-box DSP rigs stay frame-aligned with zero drift.
- **Clock Ownership Rule:** The mixer is **`MIXER_CLOCK_MASTER`** by default. An external module may never silently hijack the house `24.576 MHz` PTP VCXO clock; any external-clock mode requires explicit user opt-in in `CH32H417` configuration.

### 5.2 Framing, Training & Deterministic Latency
- **Fixed-Latency Synchronous Audio Slots:** Carries `24-bit` (`L24`) or `32-bit` fixed-point PCM audio words packed in deterministic TDM/LVDS frames, preserving the **`~60–85 µs` round-trip target @ `48 kHz`** (`~21 µs` @ `96 kHz`, `PENDING_MEASUREMENT`).
- **Self-Verifying Link Alignment:** Dedicated link-training / frame-sync comma word (`SYNC_WORD`) + rolling **CRC/parity** over frame headers and in-band control words. Receivers perform automatic bit-slip / word-alignment during `TRAIN` state before asserting `LINK_UP`.
- **In-Band Telemetry & Parameter Channel:** Reserves a small deterministic control/status timeslot inside each superframe for real-time metering, clipping/fault flags, latency reporting, and lightweight parameter updates without disturbing audio timing.

### 5.3 Versioning, Device ID & Capability Discovery
Every compliant third-party module identifies itself cleanly before audio unmutes—supporting both **out-of-band `I2C` DNA EEPROM** (inspired by SYZYGY DNA, readable even while the module FPGA is unconfigured or powered down) and **in-band handshake headers**:

| Field | Description |
|---|---|
| **`proto_major` / `proto_minor`** | Semantic protocol version. Mixer enforces `proto_major` match; incompatible major versions stay safely muted and report a diagnostic message on the `CH32H417` UI. |
| **`vendor_id` / `device_id`** | Globally allocated vendor + product identifier (with an open experimental range e.g. `0xFFF0–0xFFFF` for DIY/prototype modules). |
| **`hw_rev` / `fw_rev` / `serial`** | Revision and unique serial for multi-module disambiguation and telemetry logs. |
| **`device_class`** | Standardized profile: `0x01` WMAS Baseband, `0x02` Co-Located Mixer Stack (`Unit A/B`), `0x03` External ADC/DAC Stagebox, `0x04` External DSP/FX Co-Processor, `0x05` Recorder/Analyzer, `0xFF` Custom/Experimental. |
| **`ch_tx` / `ch_rx` & `rates_mask`** | Active audio channel counts (up to port bandwidth) and supported rates (`48 kHz` / `96 kHz`). |
| **`fixed_latency_samples`** | Declared deterministic round-trip/pipeline latency in samples so the mixer's **Auto-PDC** engine can align the module automatically (also verifiable via fabric **Insert Ping**). |
| **`flags`** | Superframe sync required, insert-capable, clock-master/slave capability, power requirements. |
| **`port_label` (ASCII)** | Optional short label surfaced to `ST7789` LCD and Mixing Station patchbay. |

#### 5.3.1 Frozen I2C DNA EEPROM Binary Manifest (`LVDS-EXP v1.0` — `ECO-003`)
The out-of-band I2C DNA EEPROM image is a fixed **64-byte big-endian** structure (`tools/lvds_dna_eeprom.py`), protected by **CRC-16/CCITT-FALSE** (`poly = 0x1021`, `init = 0xFFFF`, no reflect, `xorout = 0x0000`, matching `fpga/rtl/lvds_expansion_link.sv`):

| Byte Offset | Size | Field | Encoding / Rules |
|---|---|---|---|
| `0..3` | `4 B` | `magic` | ASCII `"LVDE"` (`0x4C 0x56 0x44 0x45`) |
| `4` | `1 B` | `proto_major` | `uint8` (`1` for `LVDS-EXP v1.x`) |
| `5` | `1 B` | `proto_minor` | `uint8` |
| `6..7` | `2 B` | `vendor_id` | `uint16` BE (`0xFFF0–0xFFFF` experimental/DIY) |
| `8..9` | `2 B` | `device_id` | `uint16` BE |
| `10..11` | `2 B` | `hw_rev` | `uint16` BE |
| `12..13` | `2 B` | `fw_rev` | `uint16` BE |
| `14..17` | `4 B` | `serial` | `uint32` BE |
| `18` | `1 B` | `device_class` | `uint8` (`0x01`–`0x05`, `0xFF` per §5.3) |
| `19` | `1 B` | `ch_tx` | `uint8` (`0..32`) |
| `20` | `1 B` | `ch_rx` | `uint8` (`0..32`) |
| `21` | `1 B` | `rates_mask` | `uint8` (bit `0` = `48 kHz`, bit `1` = `96 kHz`; bits `7:2` = `0`; non-zero) |
| `22..23` | `2 B` | `fixed_latency_samples` | `uint16` BE |
| `24..25` | `2 B` | `flags` | `uint16` BE: bit `0` `SUPERFRAME_REQ`, bit `1` `INSERT_CAPABLE`, bit `2` `CLK_MASTER_CAP`, bit `3` `CLK_SLAVE_CAP`, bit `4` `SELF_POWERED`; bits `15:5` = `0` |
| `26..41` | `16 B` | `port_label` | Printable ASCII (`0x20..0x7E`), NUL-padded (`0x00` after first NUL) |
| `42..61` | `20 B` | `reserved` | Must be `0x00` |
| `62..63` | `2 B` | `crc16` | `uint16` BE, CRC-16/CCITT-FALSE over bytes `0..61` |

### 5.4 Fault Containment & Zero-Glitch Failover
- **Hot-Unplug / Sync-Loss Protection:** If `PRSNT_N` deasserts, `RX_CLK` stops, or consecutive frame-CRC errors exceed threshold, the Artix-7 FPGA immediately:
  1. Executes a click-free ramp-to-mute on standalone input/output slots, or a **`4`-sample hardware watchdog crossfade to dry** on insert loops (matching `GAP-11` insert safety semantics).
  2. Never stalls or glitches local analog, `AES67`, `USB`, or the other LVDS port.
  3. Raises an `IRQ` to `CH32H417` to log the fault and mark the port `OFFLINE`.

---

## 6. Connector & Mechanical Architecture (`GAP-19` — `PENDING_DECISION`)

Before locking the mainboard schematic and rear-panel mechanical cutouts, `GAP-19` must select the physical connector strategy for Port 1 (`Bank 34`) and Port 2 (`Bank 16`):

| Option | Physical Standard | Pros | Tradeoffs / Considerations |
|---|---|---|---|
| **Option A — Adopt SYZYGY (Open Standard)** | Opal Kelly **SYZYGY Standard** (Samtec `QSE`/`QTE` mezzanine + `I2C` DNA EEPROM) | Truly open, free-to-license spec; avoids inventing a connector; built-in DNA EEPROM & ecosystem of existing FPGA peripherals. | Designed for **board-to-board mezzanine** cards (requires an internal or recessed rear expansion bay in the 1U chassis), not rugged external rack cabling. |
| **Option B — Rugged Cabled LVDS (`26-pin MDR` or `Mini-SAS HD` / `SFF-8644`)** | Shielded locking twinax/twisted-pair external cable (`< 2 m`) — cf. Rohde & Schwarz `26-pin MDR` IQR | Touring-grade mechanical retention on the 1U rear panel; ideal for external WMAS base station, stacked `Unit B`, or external third-party rack boxes. | Requires publishing our own connector pinout + mechanical/cable spec alongside the open wire protocol. |
| **Option C — Hybrid Allocation** | E.g., `1×` internal/bay **SYZYGY** slot + `1×` rugged rear-panel cabled LVDS port (or rear-panel cabled ports with an optional passive SYZYGY breakout carrier in the Dev Kit) | Supports both rugged `< 2 m` rack cabling *and* direct SYZYGY mezzanine experimentation over the exact same logical protocol. | Two physical form factors to document and stock in the Dev Kit. |

---

## 7. Third-Party LVDS Expansion Development Kit (ADK)

To make third-party adoption practical from day one, the project will publish an open-licensed **LVDS Expansion Development Kit** containing four deliverables:

1. **Open Specification & Licensing Package:**
   - Complete electrical specification (LVDS eye/skew limits, `100 Ω` impedance, ESD compliance, buffer characteristics, connector pinout, mechanical drawings).
   - Complete wire-protocol specification (`LVDS-EXP v1.x` state machine, training pattern, TDM framing, CRC polynomial, `I2C` DNA EEPROM map, Device ID registry).
   - **Permissive Open License** (e.g., CERN-OHL-P/S for hardware, Apache-2.0/MIT for reference HDL and testbenches) so third parties can build open or commercial modules without NDA barriers.
2. **Hardware Development Kit (Reference Carrier & Breakout):**
   - **LVDS Breakout & Loopback PCB (KiCad):** Exposes the exact production connector, LVDS buffer, ESD array, probe test points, external `I2C` DNA EEPROM programmer header, and hardware loopback jumper mode.
   - **Nexys Video (`ECO-001`) Adapter Path:** An FMC-LPC-to-LVDS-Port adapter card (or Pmod/FMC carrier) so both core maintainers and third parties can develop and run `Gate B1` hardware compliance tests on a stock **Digilent Nexys Video** before custom mixer PCBs exist.
   - **KiCad Reference Library:** Drop-in schematic sheet, symbol, and footprint for the third-party module front-end (connector + ESD + LVDS buffer + DNA EEPROM).
3. **Vendor-Neutral Reference Gateware (`fpga/`):**
   - Synthesizable SystemVerilog **LVDS Expansion Endpoint IP** (`lvds_exp_phy_wrap`, `lvds_exp_framer`, `lvds_exp_deframer`, `lvds_exp_ctrl_fsm`) with vendor primitives (`ISERDESE2`/`OSERDESE2`/`IDELAYE2`) strictly isolated in wrappers so third parties targeting AMD/Xilinx, Lattice (`ECP5`), or Altera/Intel FPGAs can reuse the protocol core directly.
   - Reference examples: (a) **Bit-Exact Loopback / Pattern Gen**, (b) **External `48/96 kHz` Converter / Recorder Bridge**, (c) **Minimal External DSP Insert Module**.
4. **Oracle-First Compliance Verification Suite (Aligned with `docs/13`):**
   - **`cocotb` / `Verilator` Protocol Compliance Suite:** Frozen golden vectors testing link training, `48 kHz` / `96 kHz` bit-exact audio transfer (`0` tolerance, Tier 1), `2 kHz` superframe phase lock, CRC error injection, hot-unplug failover, and `proto_major` mismatch rejection.
   - **EEPROM / DNA Image Generator CLI:** Python utility generating and validating compliant Device ID / capability EEPROM binaries from a YAML manifest.

---

## 8. Verification & Acceptance Plan (`PENDING_MEASUREMENT`)

No hardware measurements have been recorded yet. Before releasing the LVDS Expansion Development Kit as `VALIDATED`, the following gates must pass and be archived under `reports/`:

1. **Simulation Gate (`Gate A2` — Tier 1 Bit-Exact):**
   - `Verilator`/`cocotb` loopback + error-injection suite (`0` audio bit errors across `48 kHz` & `96 kHz`, deterministic latency match, clean CRC/link-loss mute & `4`-sample insert crossfade).
   - `Icarus` 4-state reset/X-propagation test + `SymbiYosys` formal proof of link-training FSM, async FIFO pointers, and mute-on-fault invariants.
2. **Signal Integrity & Electrical Margin (`PENDING_MEASUREMENT`):**
   - Eye diagram, jitter, and skew verification across the full `< 2 m` cable + production LVDS buffer + ESD array at maximum lane bit rate.
   - Verify fail-safe receiver state on open, shorted, and unpowered cables.
3. **Fault & ESD Survival (`PENDING_MEASUREMENT`):**
   - Hot-plug / hot-unplug mid-audio (`≥ 50` cycles) with zero FPGA latch-up and zero audible clicks on unaffected mixer buses.
   - ESD contact/air discharge testing at connector pins verifying buffer/ESD protection saves the Artix-7.
4. **Third-Party Bring-Up Proof (`Gate B1` / `M4`):**
   - Build and enumerate an independent reference third-party module (e.g., loopback/recorder endpoint on a separate dev board) over both `LVDS Port 1` and `LVDS Port 2`, confirming automatic Device ID discovery, crossbar patching, Insert Ping latency match, and bit-exact capture.
