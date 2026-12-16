# Unit A / B Stacking Protocol & Failover

Two `1U` units (**Unit A** master + **Unit B** worker) link over `1 Gbps` Ethernet carrying `PTPv2` clock sync, `AES67` (`L24` RTP) audio streams, `UDP 0xDFAC` control/telemetry, and Mixing Station state—or, when co-located in the same rack (`< 2 m`), via an optional direct synchronous `SFP+` / LVDS FPGA link (see [Artix-7 FPGA Architecture](11-fpga-dsp-architecture.md#5-direct-synchronous-wmas--co-located-stacking-link-future-expansion)).

> [!NOTE]
> **AES67 / Ethernet Ownership (Open Decision Gap):** Per [Artix-7 Chip & Board Selection](12-fpga-chip-and-board-selection.md#4-decision-gaps-open--must-resolve-before-schematic-capture), `1 Gbps` RGMII (`PTPv2` + `AES67` + dual-PHY stacking) is currently open between **Option A** (`CH32H417` owns `1 Gbps` Ethernet) and **Option B** (`Artix-7 FPGA` owns `verilog-ethernet` + `malarisch/AES67`, forwarding `UDP 0xDFAC` / Mixing Station control to `CH32H417` over `SPI2`). This document covers both cleanly.

---

## 1. Role Split in a Stacked Pair (`Unit A` + `Unit B`)

| Responsibility | Unit A (Master) | Unit B (Worker / Stagebox-DSP Node) |
|---|---|---|
| **Clock Authority** | `PTPv2` Grandmaster (or primary PTP lock leader); locks local `24.576 MHz` VCXO + `CDCLVC1108` clock tree | `PTPv2` Slave; disciplines its `24.576 MHz` VCXO + DAC servo (or `CS2100-CP` `CLK_IN` fallback) to Unit A's PTP clock so `AUDIO_BCLK` / `AUDIO_FSYNC` remain phase-locked |
| **External Control & UI** | Primary Mixing Station endpoint, main `ST7789` LCD/encoder show-status view, and system coordinator | Follows `UDP 0xDFAC` commands from Unit A; local `ST7789` displays `WORKER` role, link status, and local I/O meters |
| **Analog Front-End (`16 In / 16 Out`)** | Owns local `16` analog inputs (`THAT6263`/`THAT1580`/`PGA2500`, `4×2` vocal transformer matrix, `-20 dB` pad `K_LINE`, `+48 V`) and `16` analog outputs (`Out 1–8` XLR, `Out 9–16` DB25 IEM) + cue out | Owns local `16` analog inputs and `16` analog outputs; exposes them as assignable sources/destinations over `AES67` (or `SFP+`/LVDS) + `UDP 0xDFAC` |
| **Channel & Bus DSP (`Artix-7 FPGA`)** | Processes channels, `32` buses, `Main`, and `8` `Matrix` outputs for the combined system | Processes local Unit B inputs, optional local monitor/IEM sub-mixes, or offloaded channel/bus strips per `UDP 0xDFAC` assignments |
| **AES67 Streams (`RTP L24`)** | Publishes master bus/main/matrix/direct streams and subscribes to Unit B / external `AES67` sources | Publishes its `16` local mic/line inputs (and optional local mixes) as multicast `AES67` streams; receives return/IEM/bus feeds |

---

## 2. PTPv2 Clock Sync & `24.576 MHz` Clock Locking

1. **Master (`Unit A`):** The network host (`CH32H417` in Option A, or `Artix-7 FPGA` `verilog-ethernet`/`malarisch` in Option B) runs `PTPv2` (`IEEE 1588-2008`, `UDP 319/320`) as Grandmaster (or locks to an external PTP Grandmaster and acts as boundary/leader for Unit B). Its `24.576 MHz` VCXO (or `CS2100-CP` fallback) generates `MCLK_MASTER` distributed via `CDCLVC1108`.
2. **Worker (`Unit B`):** Unit B tracks `PTPv2` Sync/Follow_Up/Delay_Req messages from Unit A over `1 Gbps` RGMII, computes clock offset/drift, and disciplines its local `24.576 MHz` VCXO via a 16-bit DAC (or `CS2100-CP` `CLK_IN` pulse-train fallback) so Unit B's `MCLK_MASTER` and `48 kHz` / `96 kHz` `AUDIO_FSYNC` stay phase-locked to Unit A.
3. **Synchronous TDM8:** Because both units share a common PTP-disciplined sample clock, `AES67` `L24` packets (`1 ms` / `48` samples @ `48 kHz`) exchanged between Unit A and Unit B require no asynchronous sample-rate conversion (ASRC). *(When co-located via the optional `SFP+`/LVDS link, `AUDIO_FSYNC` locks directly without `AES67` packetization.)*

---

## 3. Audio Channel Mapping & Namespace Conventions

To prevent ID collisions when both units expose `16` analog inputs, `16` analog outputs, and `32` buses, `UDP 0xDFAC` and the Mixing Station bridge enforce explicit unit prefixes:

- **Physical Inputs:** `A:In 1–16` (Unit A `4× TLV320ADC5140`), `B:In 1–16` (Unit B `4× TLV320ADC5140`)
- **Physical Outputs:** `A:Out 1–16`, `B:Out 1–16` (`Out 1–8` XLR, `Out 9–16` DB25 IEM)
- **Mix Buses:** `A:Bus 1–32`, `B:Bus 1–32`
- **Main & Matrix:** `A:Main`, `A:Matrix 1–8`, `B:Main`, `B:Matrix 1–8`

### Unit B → Unit A Audio Flow
1. Unit B's `4× TLV320ADC5140` capture `B:In 1–16` into its **Artix-7 FPGA** over `2×` TDM8.
2. **Transport Path:**
   - *Remote Stagebox (`10–100 m`, `1 Gbps` Ethernet):*
     - *Option A (`CH32H417` AES67):* Unit B's FPGA sends channels to Unit B's `CH32H417` over `TDM_FPGA_TO_CH32_D[0..3]` → multicast `AES67` `L24` RTP (`239.69.x.x`, `1 ms` `ptime`) → Unit A's `CH32H417` → `TDM_CH32_TO_FPGA_D[0..3]` → Unit A's **Artix-7 FPGA**.
     - *Option B (FPGA AES67):* Unit B's **Artix-7 FPGA** packetizes `L24` RTP directly via `verilog-ethernet` + `malarisch/AES67` → `1 Gbps` Ethernet → Unit A's **Artix-7 FPGA** (bypassing `CH32H417` TDM8 links entirely).
   - *Co-Located Rack (`< 2 m`, Optional `SFP+`/LVDS):* Direct sample-synchronous FPGA-to-FPGA `SFP+` (`Aurora`/`8B/10B`) or LVDS TDM (`~60–85 µs` round-trip, zero `AES67` jitter buffer).
3. Unit A's **Artix-7 FPGA** maps incoming `B:In` channels to any mixer strip via `src_id`.
4. Return feeds (`A:Bus`, IEM mixes, or `A:Main` outputs) travel back to Unit B over the reverse path → Unit B **Artix-7 FPGA** → `2× PCM3168A` (`B:Out 1–16`). IEM return buses (`Out 9–16`) can bypass global PDC (`docs/11` Section 4) to preserve minimum monitor latency.

---

## 4. Relay & Transformer State Ownership

Preamp gain (`THAT6263`), `+48 V` phantom power, `-20 dB` front-end pad relays (`K_LINE`: `PAD_IN` / `PAD_OUT`), and the `4×2` vocal transformer matrix (`K_XFMR_A/B`) remain strictly local to whichever unit owns the physical jack:

- Unit A never writes Unit B's `SPI1` / `74HC595` latches directly.
- When a song cue or user action on Unit A changes a `B:In` preamp/relay setting, Unit A sends a compact `UDP 0xDFAC` **scene/relay command** to Unit B.
- Unit B executes its own local safe switching sequence:
  1. Fade affected channel(s) down (`~10–20 ms`)
  2. If turning `+48 V` OFF (e.g., entering `PAD_IN` / line mode), latch `K_48V = 0` first and **wait for phantom & blocking-cap discharge (`~200–500 ms`)** before switching `K_LINE`
  3. Toggle `5× 74HC595` latches over `SPI1` with mutual exclusion (`K_LINE = 1` blocks `K_48V = 1`) and wait `~10–15 ms` for `G6K-2F-Y` relay contact settling
  4. Apply target preamp gain (`+1 dB` default in line mode, or target mic gain) and fade back up

---

## 5. `UDP 0xDFAC` Frame Structure (Overview)

`UDP 0xDFAC` (port `57260`) carries low-latency control, parameter sync, scene/relay commands, and meter/health telemetry between Unit A and Unit B.

```text
 0                   1                   2                   3
 0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|         Magic (0xDFAC)        |  Ver  | Type  |     Flags     |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|                        Sequence Number                        |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|   Src Unit    |   Dst Unit    |         Payload Length        |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|                     Payload (TLV / Structs)                   |
|                              ...                              |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
```

- **Message Types (`Type`):**
  - `HEARTBEAT / ROLE`: Link keepalive, `MASTER`/`WORKER` role state, PTP lock status, and firmware/unit IDs.
  - `PARAM_SET / PARAM_SYNC`: Channel strip (`src_id`, EQ, comp, delay), bus send, and output patch updates using `A:` / `B:` namespaces.
  - `SCENE_RELAY`: Atomic preamp gain, `+48 V`, `K_LINE`, and `4×2` vocal transformer matrix requests for `B:In 1–16`.
  - `METER_TELEM`: Compact peak/clip/status meter blocks from Unit B to Unit A for unified Mixing Station display.

### Future TODO: Reliable Delivery & Safe State for `SCENE_RELAY`
> [!WARNING]
> **Open Design Item (Deferred):** `UDP 0xDFAC` does not yet define ACK/retry semantics, idempotent sequence handling, or safe-state recovery on lost packets. Because `SCENE_RELAY` switches `+48 V` phantom power and physical relays remotely on Unit B, reliable delivery (e.g., sequence-acked commit or state-versioned resync) and deterministic safe-state behavior on packet loss must be specified before implementing stacking control firmware.

---

## 6. Failover, Link-Loss & Standalone Behavior

- **Link-Loss Detection:** Both units monitor `1 Gbps` RGMII PHY link state (`RTL8211F` / `DP83867IR`) (or `SFP+` LOS when co-located) and `UDP 0xDFAC` heartbeat timeouts.
- **Unit A Behavior when Unit B Drops:**
  - Unit A marks all `B:*` `AES67` sources and `B:*` telemetry as `OFFLINE` and cleanly mutes/zeros the corresponding `B:*` input slots in the **Artix-7 FPGA** (and `TDM_CH32_TO_FPGA` in Option A).
  - Unit A's `CH32H417` `SAI` TDM8 DMA and **Artix-7 FPGA** audio loops **never stall** waiting on network packets or `UDP 0xDFAC` ACKs.
  - Mixing Station and Unit A's `ST7789` UI surface a non-blocking `UNIT B OFFLINE` status banner.
- **Unit B Behavior when Link Drops:**
  - If `PTPv2` lock is lost, Unit B holds its `24.576 MHz` VCXO DAC (or `CS2100-CP` fallback) at the last valid control voltage/frequency without glitching local TDM8 clocks.
  - Unit B transitions from `WORKER` to a **safe standalone/local fallback state** (preserving local `48 V`/relay hardware states, muting stale network return feeds, and continuing local I/O or pre-configured local monitor mixes) until `1 Gbps` link + `PTPv2` + `UDP 0xDFAC` sync recover.
