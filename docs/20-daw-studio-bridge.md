# 20 — DAW & Studio Monitoring Bridge (Pro Tools & Ableton Live)

> **Status:** `PENDING_DECISION` (`GAP-21`) — Extends the `diy-aes67-mixer` 1U hardware platform to serve dual duty as both a **standalone live FOH/IEM mixer** and an **HDX + MTRX Studio-class low-latency DAW tracking & cue-monitoring rig** for **Pro Tools** and **Ableton Live**, without modifying the locked Artix-7 I/O bank map (`ECO-001`) or PCIe BAR0 register map (`ECO-004`).

---

## 1. Dual-Duty Architecture & Repo Boundary

The exact same `1U` unit (`16` analog preamps/ADCs, `16` balanced outputs + `4×2` transformer vocal matrix, Artix-7 `32×32` crossbar + DSP, `AES67`/`USB` audio, and `GAP-11` `8`-sample PCIe VST3 offload on `AAEON COM-MTHC6` Windows 11 IoT Enterprise or `M4 Mac mini`) switches between **Live FOH/IEM** and **Studio Tracking** purely via scene/control-client state.

To keep `diy-aes67-mixer` license-clean and its FPGA/firmware CI fast (avoiding proprietary Avid AAX SDK / PACE signing dependencies), the DAW integration splits strictly along the **`SURF v1`** boundary ([docs/19](19-dsp-control-graph-and-surface-protocol.md)):

- **`diy-aes67-mixer` (this repo):** Owns the wire contract (`SURF v1` extensions, if any), clickless punch-in crossfade primitives in the FPGA/control graph, and latency/verification specs.
- **Companion repo (`mixer-daw-bridge`, paralleling `mixer-control`):** Owns the host-side **DAW Bridge Core daemon**, thin DAW control adapters (**Pro Tools EUCON**—passed through to `mixer-control`—and **Ableton Live Python Remote Script**), and the single-codebase **JUCE companion plugin** (`VST3`/`AU` + `AAX`).

```text
  [Pro Tools]                                   [Ableton Live]
   ├─ EUCON (Ethernet ◄──► mixer-control) ┐      ├─ Python Remote Script (LOM) ──┐
   └─ Companion AAX (JUCE) ───────────────┼──► [mixer-daw-bridge Core Daemon] ◄──┤
                                          │     • Track ↔ (src_id, insert_slot)  │
                                          │     • DAW playback latency offset    │
                                          │     • Punch-in / auto-input timing   │
                                          │     • Scene & tempo sync             │
                                          └───────┬──────────────────────┬───────┘
                                                  │ SURF v1 (UDP/TCP)    │ 2.5GbE UDP/OSC
                                                  ▼                      ▼
                                     [CH32H417 Control Core] [COM-MTHC6 / M4 VST3 Host]
                                     (dsp_ctrl_graph -> SPI2)(8-smp PCIe DMA VST3 Racks)
                                                  │                      ▲
                                                  ▼                      │ PCIe Gen2 ×1 (ECO-004)
                                     [Artix-7 FPGA Crossbar & DSP (tdm_crossbar_router)]
                                      • Live inputs → Zero-latency cue buses (pdc_bypass=true)
                                      • DAW playback stems (AES67 / USB) summed into cue buses
                                      • Dry (or post-DSP Print) feed → DAW record inputs
```

---

## 2. Tracking Modes: Monitor-Only vs. Print / Commit

Modern studio workflows separate **low-latency tracking/cue processing** from **latency-tolerant mixdown processing** (linear-phase EQ, lookahead compressors, convolution reverbs). The bridge supports both standard studio modes per strip without requiring native CPU clones of FPGA/hardware DSP:

1. **Monitor-Only (Comfort Cue — Default):**
   - `diy-aes67-mixer` feeds the **dry** preamp/ADC signal (pre-DSP) to the DAW over `AES67` or `USB` for recording.
   - Simultaneously, the live input passes through the FPGA strip and/or `GAP-11` `8`-sample PCIe VST3 rack (with `4`-sample hardware watchdog dry failover) into the artist's monitor/cue buses (`pdc_bypass = true`).
   - On playback, the engineer hears the DAW's own latency-tolerant native mix chain.
2. **Print / Commit:**
   - The crossbar taps the strip **post-DSP / post-insert** into the `AES67`/`USB` send feeding the DAW record input (analogous to printing through outboard hardware).

---

## 3. DAW-Specific Control Adapters

### 3.1 Ableton Live Adapter (Recommended First Prototype)
Ableton Live requires no proprietary SDK agreements or PACE signing, making it the fastest target to validate end-to-end:
- **Control Surface (`Live Object Model` Python Remote Script):** Exposes direct, unlimited-track, real-time access over a local UDP socket to:
  - Track names, colors, `arm`, `current_monitoring_state` (`In` / `Auto` / `Off`), mute, solo, volume, pan, and **all Return/Send levels** (`mixer_device.sends[i]`, no banking limits).
  - Exact track audio input assignment (`input_routing_channel`) for automatic `src_id` binding.
  - Transport & tempo (`is_playing`, `record_mode`, `session_record`, `punch_in`, `punch_out`, `tempo`).
- **Zero-Latency Monitoring Guard:** In hardware zero-latency mode, armed tracks run with Ableton Monitor set to **`Off`** (Ableton records silently and plays back existing clips, while the FPGA supplies the live cue feed). The Remote Script watches `arm` + `record_mode` + `current_monitoring_state` to toggle the FPGA live monitor route and prevent accidental double-monitoring.
- **Live Show Bonus:** The same Remote Script lets an indie band's Ableton backing-track/click session fire `SURF v1` `SCENE_RECALL` and `PARAM_SET` automation song-by-song on stage.
- **Companion Plugin:** Standard **VST3 / AU** build of the JUCE companion plugin (no signing barrier).

### 3.2 Pro Tools Adapter (EUCON + MTRX/HDX Workflow)
Pro Tools' native CoreAudio/ASIO engine supports up to `64` I/O channels over `AES67` (virtual soundcard/driver) or `USB`, which covers `16`–`32` tracking channels + cue stems:
- **EUCON Bridge (Primary — Passed Through to `mixer-control`):**
  - Eliminates HUI's 8-channel banking, 32-track ceiling, and MIDI/SysEx jitter.
  - Exposes full high-resolution Ethernet access to Pro Tools track names, colors, **I/O input path assignments** (automatically resolving each track's `src_id` without manual selection in the plugin), faders, pans, mutes, solos, **record-arm / input-monitor**, **all aux sends (A–J) with bus names**, plugin parameters, and transport state.
  - **Dual-Duty Control Surface:** Passing EUCON through to `mixer-control` lets the exact same physical surface act as a native Pro Tools EUCON controller in the studio while simultaneously mirroring Pro Tools aux sends, mutes, and arm/input states into `SURF v1` (`CH32H417`) so the FPGA zero-latency cue mixes stay locked to Pro Tools.
  - **Pro Tools Built-In Low Latency Monitoring Disabled:** Leave Pro Tools' native Low Latency Monitoring **OFF** so Pro Tools never bypasses inserts or sends on record-armed tracks. Instead, during live input/record punch-in, EUCON (or the companion AAX plugin) mutes the armed track's DAW output to the monitor buses (Pro Tools still records muted tracks cleanly) while the FPGA executes the latency-aligned `2–5 ms` crossfade onto the live hardware input.
- **Companion AAX Plugin (Thin JUCE AAX target):**
  - Since EUCON already resolves `src_id` from the track's I/O input assignment, the companion AAX plugin stays minimal: it binds the track to its `COM-MTHC6` VST3 rack (`insert_slot` / `vst3_rack_id`), stores/recalls the VST3 rack state (`IBStream` chunk) inside the `.ptx` session file, reads `AAX_ITransport` for tight play/record transitions, and optionally embeds remote VST3 parameter/editor UI ([docs/14 §6.2](14-m4-mac-thunderbolt-pcie-vst3-host.md#62-remote-plugin-ui-strategies)).

---

## 4. Punch-In / Auto-Input Crossfade & `SURF v1` Primitives (`GAP-21` Scope)

Seamless QuickPunch / Auto-Input requires switching a cue bus between **DAW playback stem** (arriving delayed by the DAW output buffer) and **live FPGA input** (`< 1 ms`) without comb filtering, clicks, or dropouts:

1. **Latency-Aligned Transition:** When the DAW enters Record at a punch-in point, the last few milliseconds of pre-recorded playback audio are still draining out of the DAW output buffer into the FPGA's `AES67`/`USB` RX port. The bridge daemon schedules the FPGA live-monitor unmute/mute offset by the configured DAW playback buffer latency.
2. **Clickless Hardware Crossfade (`2–5 ms`):**
   - `diy-aes67-mixer` already defines a `4`-sample dry failover crossfade (`pcie_insert_wrapper.sv`), a `unit_failover_crossfader.sv`, and a `2–5 ms` clickless swap fade target in `GAP-20`.
   - `GAP-21` will decide whether to expose a **ramp-duration flag** (e.g., `0 ms` immediate vs. `3–5 ms` equal-power/linear ramp) in `SURF v1` `ROUTE_SET` (`flags` byte, currently reserved in [docs/19 §4.2](19-dsp-control-graph-and-surface-protocol.md#42-message-types)) so DAW punch-in/out route toggles execute clicklessly in hardware without adding a separate protocol message.
3. **Clock Lock Rule:** The DAW host audio interface (`AES67` virtual soundcard or `USB` UAC2/ASIO) must stay locked to the mixer's **`24.576 MHz` PTP-disciplined VCXO** master clock so live FPGA paths and DAW playback stems never drift.

---

## 5. Phased Implementation Roadmap & Verification Gates

No DAW punch-in or host-transport timings have been measured yet (`PENDING_MEASUREMENT`).

1. **Phase 0 — Contract Freeze (`diy-aes67-mixer`):**
   - Finalize `SURF v1` `ROUTE_SET` ramp/crossfade `flags` bit and DAW auto-input semantics alongside `GAP-20` Phase 2 strip RTL.
2. **Phase 1 — Ableton Live Remote Script + `mixer-daw-bridge` Core:**
   - Validate `Ableton LOM → Bridge Daemon → SURF v1` against the host-side `firmware/ch32h417/dsp_ctrl_graph` simulator (`ROUTE_SET`, `PARAM_SET`, `SCENE_RECALL`, and auto-input mute/unmute).
3. **Phase 2 — Unified JUCE Companion Plugin (`VST3`/`AU` + `AAX`) & Pro Tools EUCON Adapter:**
   - Implement track ↔ `(src_id, insert_slot, vst3_rack_id)` binding, `.als`/`.ptx` VST3 state chunk recall, remote parameter/UI control to `COM-MTHC6`, and Pro Tools **EUCON** passthrough to `mixer-control` + `SURF v1` cue mirroring.
4. **Phase 3 — Hardware-in-the-Loop Validation (`PENDING_MEASUREMENT`, depends on `GAP-11` & `GAP-20`):**
   - Measure end-to-end QuickPunch / Auto-Input alignment (scope/loopback capture verifying zero double-monitoring flam and click-free `2–5 ms` crossfade) over `AES67` and `USB` on `Nexys Video` + `COM-MTHC6` + Ableton Live / Pro Tools, and archive results under `reports/`.
