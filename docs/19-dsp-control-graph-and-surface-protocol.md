# DSP Control Graph, Scene Format & External Control Surface Protocol

*(Reference specification for [ECO-005](../eco/ECO-005-dsp-control-graph-and-strip-order.md) / `GAP-20`. Builds on `params/control_metadata.yaml` (`ECO-002` / `GAP-13`), `firmware/ch32h417/mixer_ctrl_app.{h,c}`, `fpga/rtl/m3a_system_top.sv`, and `docs/11-fpga-dsp-architecture.md`.)*

---

## 1. Architectural Partitioning

The mixer control host (`CH32H417` on Unit A, or a host-side simulator during pre-PCB development) is the **single source of truth** for all DSP state, routing, scenes, and safety interlocks. External control surfaces (`mixer-control`, Mixing Station, OSC/MIDI bridges) are thin clients speaking a decoupled binary protocol—they never write SPI registers or raw FPGA coefficients directly.

```text
  [mixer-control hardware]     [Mixing Station / OSC / Web UI]
              \                              /
               v     Ethernet (UDP/TCP)     v
       +--------------------------------------------+
       |  External Control Surface Wire Protocol v1 |  (HELLO/CAPS, PARAM_SET,
       |  (thin adapters -> canonical control core) |   STRIP_CHAIN_SET, ROUTE_SET,
       +--------------------------------------------+   SCENE_RECALL, METER_TELEM)
                             |
                             v
       +--------------------------------------------+
       |     Canonical DSP Control Graph Core       |  firmware/ch32h417/dsp_ctrl_graph.{h,c}
       |  * Per-strip ordered block chains[]        |  * Capability gating (fixed_strip_order)
       |  * Crossbar routing DAG + cycle rejection  |  * Automatic PDC + IEM bypass
       |  * Stereo odd/even linking + pan/balance   |  * Atomic scene snapshots (scene_epoch)
       +--------------------------------------------+
                    /                        \
                   v                          v
       [DSP Lowering -> SPI2]        [UDP 0xDFAC -> Unit B]
       (Q2.33 / Q2.30 -> FPGA)       (Remote AFE & params)
```

---

## 2. Canonical DSP Control Graph Model

### 2.1 Hardware Capability Descriptor (`dcg_caps_t`)
On startup and in every surface `HELLO/CAPS` handshake, the control core advertises what the attached FPGA bitstream supports:

| Field | v1 Pilot (`m3a_pilot_top.sv`) | Phase 2 Production (`GAP-20`) | Purpose |
|---|---|---|---|
| `fixed_strip_order` | `true` (`1`) | `false` (`0`) | Enforces fixed `EQ -> COMP -> DELAY` order in v1; unlocks arbitrary per-strip mux order & mid-chain inserts in Phase 2 |
| `stereo_comp_link` | `false` (`0`) | `true` (`1`) | Indicates whether `compressor_core` shares a stereo sidechain detector across adjacent `(2k, 2k+1)` pairs |
| `strip_count` | `8` (pilot) / `32` (full) | `32` | Number of channel strips |
| `bus_count` | `8` (pilot) / `32` (full) | `32` | Number of mix buses |
| `insert_slots` | `0`–`32` | `32` | Number of assignable PCIe VST3 (`GAP-11`) / external insert slots |

### 2.2 Per-Strip Ordered Block Chain (`chain[]`)
Each strip holds an ordered list of processing nodes (up to `DCG_MAX_CHAIN = 6` blocks):
- `DCG_BLK_EQ` (`1` sample internal latency)
- `DCG_BLK_COMP` (`1` sample internal latency)
- `DCG_BLK_DELAY` (`0..1024` samples manual + PDC alignment)
- `DCG_BLK_INSERT` (assignable insert slot `0..insert_slots-1`, with measured or configured round-trip latency `L_insert` in samples; e.g., `20` samples @ `96 kHz` for PCIe VST3 under `GAP-11`)

**Validation rules enforced before staging any update:**
1. Every block ID in `chain[]` must be valid, with no duplicate `EQ`, `COMP`, or `DELAY` in a single strip.
2. Each `DCG_BLK_INSERT` must reference a valid `insert_slot < caps.insert_slots` that is not already assigned to another strip (unique ownership).
3. If `caps.fixed_strip_order == true`, the control core rejects any chain that deviates from the v1 pilot order (`EQ -> COMP` or `EQ -> COMP -> DELAY`, with no pre-EQ or mid-chain inserts).
4. In Phase 2 (`fixed_strip_order == false`), arbitrary permutations (e.g., `INSERT -> EQ -> COMP -> DELAY` or `COMP -> EQ -> INSERT -> DELAY`) are accepted and lowered to the per-strip routing mux register.

### 2.3 Crossbar Routing DAG & Cycle Prevention
The routing matrix maps directed edges `(src_id -> dst_id)` with a `Q2.30` linear gain word (`0` = mute, `2^30` = exact unity, `2^31 - 1` = `+6.02 dB` max; matching `fpga/golden/contracts/tdm_crossbar_router.yaml`).
- **Node ID spaces:** Inputs/strips, mix buses, main L/R, matrix outputs, and physical outputs share a unified directed graph representation for cycle checking.
- **Cycle Prevention:** Before enabling any non-zero route `u -> v` (for example, bus-to-bus or matrix feedback), the control core runs a bounded depth-first search (DFS) from `v` to verify `u` is not reachable. Any edge that would form a cycle is rejected with `DCG_ERR_CYCLE` before touching the FPGA shadow bank.

### 2.4 Automatic Delay Compensation (PDC)
Matching `docs/11-fpga-dsp-architecture.md` §4:
- Each strip computes its total processing latency:
  $$L_{\text{strip},i} = \sum_{b \in \text{chain}_i} L_b$$
- For any aligned destination bus $d$ with `pdc_bypass == false`, the control core computes:
  $$L_{\max,d} = \max_{i \to d} L_{\text{strip},i}$$
  and assigns per-strip compensation delay:
  $$D_{\text{pdc},i} = \min\!\big(\max(0, L_{\max} - L_{\text{strip},i}),\; D_{\text{cap}}\big)$$
  plus user `manual_delay_samples`, clamped to the BRAM delay-line depth (`1024` samples).
- Buses marked `pdc_bypass = true` (e.g., live IEM monitor buses on `Out 9–16`) are excluded from global PDC alignment so a slow insert on FOH never delays live IEM mixes.

### 2.5 Stereo Channel Linking (`L/R` Pairs)
- Stereo channels are modeled as logical **adjacent odd/even pairs** `(2k, 2k+1)` (0-based indices; 1-based display `Ch 1/2`, `Ch 3/4`, …).
- **Pan / Balance Lowering:**
  - *Mono strip → Stereo destination pair `(dst_L, dst_R)`:* `fader_lin` × `-3 dB` constant-power pan law:
    $$g_L = g_{\text{fader}} \cdot \cos\!\left(\frac{\pi}{4}(p + 1)\right), \quad g_R = g_{\text{fader}} \cdot \sin\!\left(\frac{\pi}{4}(p + 1)\right), \quad p \in [-1, +1]$$
    quantized to `Q2.30` and committed to both destinations in the same `scene_epoch`.
  - *Stereo strip `(src_L, src_R)` → Stereo destination pair `(dst_L, dst_R)`:* balance $b \in [-1, +1]$ attenuates the opposite side (`b < 0` attenuates `R`, `b > 0` attenuates `L`) with `0 dB` at center (`b = 0`), lowered to `(src_L -> dst_L)` and `(src_R -> dst_R)`.
- **Atomic Parameter Fan-Out:** Modifying `EQ`, `COMP`, `DELAY`, or `chain[]` on either member of a linked stereo pair updates both strips together in one atomic commit.

---

## 3. Scene Snapshot Format & Atomic Recall
A scene snapshot captures the logical state needed to recreate a mix deterministically without depending on hardware register addresses:
- `schema_version` (`1`), `scene_epoch` (`uint16`, monotonic)
- Per-strip `chain[]` (ordered block list + insert slot assignments), `stereo_link` mask, `manual_delay_samples`, and parameter values keyed by `params/control_metadata.yaml` stable `uint16 num_id`
- Active crossbar routes `(src_id, dst_id, gain_q230)` and per-bus `pdc_bypass` flags
- *(Unit-local `src_id`/`dst_id` labels and colors remain non-volatile per unit, not scene-recalled, per `ECO-002` §4.)*

On `SCENE_RECALL`, the control core validates the entire snapshot (capabilities, insert uniqueness, cycle check) before mutating live state, marks dirty blocks/routes, increments `scene_epoch`, and issues a single atomic commit.

---

## 4. External Control Surface Wire Protocol v1 (`SURF v1`)

Designed for low-overhead, zero-allocation framing over `UDP` or `TCP` on the `CH32H417` `10/100M` control port (or localhost loopback during PC simulation).

### 4.1 Common Frame Header (`12` bytes, big-endian)
```text
 0                   1                   2                   3
 0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|         Magic (0x5352 = "SR") |  Ver (0x01)   |    MsgType    |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|                        Sequence Number                        |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|          Scene Epoch          |        Payload Length         |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|                      Payload (0..N bytes)                     |
|                              ...                              |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|            CRC-16/CCITT-FALSE (over Header + Payload)         |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
```

### 4.2 Message Types
| `MsgType` | Code | Direction | Payload Summary |
|---|---|---|---|
| `HELLO` | `0x01` | Surface → Mixer | Client protocol version + subscribe mask (`params`, `meters`, `scenes`) |
| `CAPS` | `0x02` | Mixer → Surface | `dcg_caps_t` (`fixed_strip_order`, `stereo_comp_link`, `strip_count`, `bus_count`, `insert_slots`, `metadata_schema_ver`) |
| `PARAM_SET` | `0x03` | Bidirectional | `num_id (u16)`, `scope (u8)`, `index (u8)`, `band (u8)`, `flags (u8)`, `value_i32 (i32)` (`x1e4` or `Q2.30`) |
| `STRIP_CHAIN_SET` | `0x04` | Bidirectional | `strip_idx (u8)`, `chain_len (u8)`, `chain_len x {block_type (u8), slot_id (u8)}` |
| `ROUTE_SET` | `0x05` | Bidirectional | `src_id (u8)`, `dst_id (u8)`, `flags (u8)`, `rsvd (u8)`, `gain_q230 (u32)` |
| `SCENE_RECALL` | `0x06` | Surface → Mixer | `scene_slot (u16)`, `flags (u16)` |
| `ACK_NACK` | `0x07` | Mixer → Surface | `acked_seq (u32)`, `status_code (u8)`, `rsvd (u8)`, `applied_epoch (u16)` |
| `METER_TELEM` | `0x08` | Mixer → Surface | Periodic (`20–50 Hz`) peak, `Q9.15` GR, `sat_flag`, and `afe_sequence` / `ERROR_SAFE` state |

---

## 5. Lowering Boundary to FPGA RTL (`GAP-20` Follow-On)
The control graph core (`firmware/ch32h417/dsp_ctrl_graph.{h,c}`) tracks dirty strips and dirty routes. A dedicated lowering pass (tracked in `GAP-20`) translates:
- `route_gain_q230` → `m3a_system_top.sv` `ROUTE_WE` (`opcode = 3`) + `ROUTE_COMMIT` (`opcode = 6`)
- `eq.*` (`f0`, `Q`, `gain_db`, `type`) → `Q2.33` SVF coefficients → `EQ_WE` (`opcode = 1`) + `EQ_COMMIT` (`opcode = 4`)
- `comp.*` (`threshold`, `ratio`, `knee`, `attack`, `release`, `makeup`, `rms_ms`, `det`) → `COMP_WE` (`opcode = 2`) + `COMP_COMMIT` (`opcode = 5`)
- Remote `B:*` parameters and AFE relays → `ctrl_dfac_bridge.{h,c}` (`UDP 0xDFAC`)

### Console admission and addressing

Call `msb_init_console` with the connected sample rate, main and matrix
counts and matching strip and bus caps. Legacy `msb_init` has no coefficient
sample rate and rejects PARAM_SET. The controller must keep its bank dedicated
to console descriptors. Allocate the bridge statically and verify target SRAM.

SURF route IDs are zero-based. Strips occupy 0 through 31 and buses start at
32. The console extension assigns 64 and 65 to the two mains and 66 through
73 to matrix outputs. A route must join adjacent stages. Both flags and
reserved bytes must be zero. A zero gain explicitly clears the crosspoint.
The extension requires matching endpoint configuration on both peers.

PARAM_SET uses the metadata's one-based instance and EQ band indices
and band zero for compression. Numeric values are signed big-endian fixed
point scaled by 10000. Enum values are unscaled ordinals. Flags must be
zero. IDs 0x0201 through 0x0204 and 0x0301 through 0x0308 replace a full
coefficient block on strip, bus or metadata-addressable main. Matrix has no
EQ or compressor in this RTL. Unsupported IDs and noncanonical values NACK.

The single main processing instance controls both lanes on a stereo main.
Each changed EQ band or compressor takes nine descriptors per lane. A
14-pair legacy bank rejects a stereo coefficient edit before queueing.
Main route coordinates still address L and R independently. SCENE_RECALL
flags are reserved and must be zero. See the proposed
[ECO-007 patch encoding](../eco/ECO-007-extended-console-addresses.md)
for input, output and pre/post controls.

For a route, coefficient or recall request, OK confirms queue admission at
the returned graph epoch. It is not a hardware completion event. Busy or
oversized images receive BOUNDS with the old epoch. Recall stages only
changed blocks and gains and issues a single bank commit. Leaf consumption
occurs at each block's own sample boundary. Reply failure cannot undo an
accepted transaction. A transport fault needs recovery before further edits.

### Integrated bank ownership

After coordinated reset, set spi_bank_words in the app config for the actual
bank and call msb_probe_console before receiving SURF traffic. It checks the
three capability readbacks plus the patch geometry if advertised, and reserves the SPI bank.
The legacy slot allocator and raw pair staging then return BUSY. For the
older eight-channel image use msb_init_console with the matching geometry.

Bypass IDs 0x0205, 0x0309 and 0x0402 use values 0 or 1 and band zero on
capable images. Scenes store requested masks. The SPI completion event
requires no busy or pending flag and a matching ACTIVE_EPOCH. This is a
bank-level acknowledgement. It does not prove leaf acceptance, ramp
completion or audio output. Receiver transport status and active epoch
readbacks are retried using the configured SPI fault policy.

Strip delay ID 0x0401 uses integer samples multiplied by 10000, band zero
and channel-strip scope. The dedicated post-compression delay requires
DESC_CAPS bit 2 and participates in scene recall. Unsupported requests NACK.
Reconfigure only after a coordinated reset. The static context includes
scene images and tentative state. Check the target linker map and stack
high-water mark before hardware deployment.

The physical console must arm a single insert soundcheck using
`msb_arm_ping` before accepting a start. The host must explicitly send
PARAM_SET 0x0403 with the current epoch, matrix scope, one-based channel,
band and flags zero and an unscaled value of 1. Zero requests abort. A
start reads the current busy bits and last FPGA command sequence. A
successful enqueue consumes the arm. Duplicate requests with a previous
epoch cannot inject a second impulse. This action is never stored in a
scene. Disarm on leaving soundcheck. Only matrix channels have the required
ping send and return wiring in this image.
