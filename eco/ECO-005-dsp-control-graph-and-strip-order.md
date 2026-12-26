# ECO-005: DSP Control Graph, Per-Strip Programmable Order Mux & Surface Protocol

- **Status:** `ACCEPTED`
- **Date:** 2026-12-26
- **Related Gap:** `GAP-20` (also interacts with `GAP-11`, `GAP-13`)
- **Affected Files:** `eco/BACKLOG.md`, `docs/19-dsp-control-graph-and-surface-protocol.md`, `firmware/ch32h417/dsp_ctrl_graph.h`, `firmware/ch32h417/dsp_ctrl_graph.c`, `firmware/ch32h417/test_dsp_ctrl_graph.c` (**No changes to `fpga/golden/`, `fpga/rtl/`, `fpga/sim/`, or `params/`.**)

## 1. Context & Problem Statement
In the verified Milestone M3A pilot RTL (`fpga/rtl/m3a_pilot_top.sv`), each channel strip is wired in a fixed processing order (`biquad_cascade_5band -> compressor_core -> tdm_crossbar_router`). Before building the upper DSP control plane, scene format, and external control surface (`mixer-control`) wire protocol, we must decide:
1. Whether strip block ordering and insert placement remain fixed or become programmable per strip.
2. Whether the control graph, scene format, and external surface protocol should include programmable strip ordering immediately or defer it to a later breaking revision.
3. How stereo channels (`L/R` pairs) map onto the mono FPGA strip/crossbar fabric.

## 2. Decision / Change
1. **Per-Strip Programmable Order Mux (Option 1 — LOCKED for Phase 2 RTL):**
   - Each channel/bus strip will support per-strip programmable ordering of its processing blocks (`EQ`, `COMP`, `DELAY`, and `INSERT` slots at any point in the chain) via a lightweight per-strip routing mux wrapper around the frozen DSP blocks (0 extra DSP48E1 slices, 0 extra crossbar MAC cycles, paired with a `2-5 ms` clickless fade-dip on live order swaps).
   - **Rejected Alternative:** Making every `EQ`, `COMP`, `DELAY`, and `INSERT` a separate port on the main `tdm_crossbar_router`, which would blow up crossbar dimensions (`N_SRC x N_DST`), MAC cycles, and per-hop latency.
   - **Phased RTL Rollout:** Keep the verified fixed-order `m3a_pilot_top.sv` untouched for Milestone M3A/M3B hardware bring-up; implement the per-strip order mux wrapper in Phase 2 (`GAP-20`).
2. **Control Graph, Scene Format & External Surface Protocol v1 (Include NOW):**
   - Model every strip in the control plane (`firmware/ch32h417/dsp_ctrl_graph.{h,c}` and `docs/19-dsp-control-graph-and-surface-protocol.md`) as an **ordered list of block nodes** (`chain[]`) feeding the **crossbar DAG** (`src_id -> dst_id`, cycle-checked, with automatic PDC latency accounting and per-bus IEM PDC bypass).
   - Advertise hardware capabilities in the surface `HELLO/CAPS` handshake (`fixed_strip_order: true` for v1 pilot bring-up, `false` once Phase 2 strip mux RTL lands). In v1, the control core validates incoming strip chains against the fixed pilot order so scene files and surface protocols never require a breaking schema change later.
3. **Stereo Channel Handling:**
   - Represent stereo channels in the control graph as logical adjacent odd/even pairs (`2k, 2k+1`) mapped onto two mono FPGA strips.
   - Lower `pan`, `balance`, and `width` directly to `Q2.30` crossbar crosspoints (zero RTL changes required).
   - Track a Phase 2 `stereo_link` sidechain detector hook in `compressor_core` under `GAP-20` so linked stereo pairs share identical gain reduction (`max(|L|, |R|)` peak or `(L^2 + R^2)/2` RMS).

## 3. Verification & Parameter Impact
- [x] `eco/ECO-005-dsp-control-graph-and-strip-order.md` and `eco/BACKLOG.md` (`GAP-20`) recorded
- [x] `docs/19-dsp-control-graph-and-surface-protocol.md` authored
- [x] Pure C99 control graph & surface protocol core (`firmware/ch32h417/dsp_ctrl_graph.{h,c}`) and unit tests (`firmware/ch32h417/test_dsp_ctrl_graph.c`) pass with `-std=c99 -Wall -Wextra -Werror`
- [x] `python tools/check_params.py`, `python tools/check_control_metadata.py`, and `python tools/verify.py check --level quick` pass
- [ ] Phase 2 FPGA per-strip order mux + `compressor_core` stereo sidechain link RTL (`GAP-20`)
