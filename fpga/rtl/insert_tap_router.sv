// -----------------------------------------------------------------------------
// insert_tap_router — Pre/Post-DSP Insert Send/Return router with delay-matched
//                     Direct-Thru bypass and hardware feedback-loop guard.
//
// Arch     : docs/01-architecture.md (Unified Insert Send/Return Patch Matrix,
//            Feedback-Loop Guard), docs/11-fpga-dsp-architecture.md §4 (fixed,
//            delay-matched pipeline latency so live bypass toggles never jump).
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (formal on control
//            logic; 4-state Icarus reset/X checks; zero-warning SV-2012).
//
// TOPOLOGY (per channel c in 0 .. N_CH-1, constant latency regardless of mode)
//   pre_in  --> [Pre-DSP Insert Mux (1 reg beat)]  --> dsp_out --> [DSP Stage]
//   post_in --> [Post-DSP Insert Mux (1 reg beat)] --> y_out   --> [Next Stage]
//
//   - Pre-DSP tap  (act_tap_post[c] == 0):
//       pre_fire  captures insert_send_data[c] <= pre_in[c] (valid when act_en)
//       dsp_out[c] <= (act_en && !bypass && insert_ret_valid) ? insert_ret_data : pre_in
//       y_out[c]   <= post_in[c] (delay-matched pass-through)
//   - Post-DSP tap (act_tap_post[c] == 1):
//       dsp_out[c] <= pre_in[c]  (delay-matched pass-through)
//       post_fire captures insert_send_data[c] <= post_in[c] (valid when act_en)
//       y_out[c]   <= (act_en && !bypass && insert_ret_valid) ? insert_ret_data : post_in
//   - Direct-Thru bypass (bypass[c] == 1 or act_en[c] == 0):
//       Both stages register their dry inputs verbatim in the exact same 1-beat
//       output registers -> ZERO latency jump when toggling Active/Direct-Thru
//       or Pre/Post-DSP live.  Total added latency = 1 (pre) + 1 (post) = 2
//       accepted sample beats in ALL modes.
//
//   Fail-safe return: when an active insert has insert_ret_valid[c] == 0, the
//   mux falls back to Direct-Thru rather than stalling the audio frame stream.
//   insert_send_valid[c] pulses whenever act_en[c] == 1 on the channel's active
//   tap handshake, allowing soundcheck / Ping Insert even while Direct-Thru is
//   engaged via bypass[c].
//
// HARDWARE FEEDBACK-LOOP GUARD (patch-time atomic BFS checker)
//   Each channel c stores an active tuple:
//     (act_en, act_tap_post, act_ext_rt, act_dst_id, act_src_id, act_bus_zd)
//   The directed zero-delay edge relation over channels 0 .. N_CH-1 is:
//     zd(u)      = act_en[u] & ~act_ext_rt[u]
//     edge(u, v) = act_bus_zd[u][v]
//                | (zd(u) & zd(v) & (act_dst_id[u] == act_src_id[v]))
//
//   On cfg_commit (accepted when cfg_ready == 1 and cfg_chan < N_CH):
//     1. Direct self-loop check (FAULT_SELF_LOOP = 2'd1):
//          cfg_insert_en && (cfg_dst_id == cfg_src_id)
//                        && (!ALLOW_EXT_SELF_ID || !cfg_ext_rt)
//        Blocked even while bypass[c] == 1 so releasing bypass later can never
//        expose a self-loop.
//     2. Zero-delay cycle check (FAULT_BUS_CYCLE = 2'd2):
//        Runs an N_CH-step BFS reachability expansion from cfg_chan over the
//        candidate graph (with cfg_chan replaced by the candidate tuple and all
//        other channels held at active).  Because the active graph is acyclic
//        by induction, any newly created cycle of length 1..N_CH must visit
//        cfg_chan.  If reach[cfg_chan] becomes 1, the commit is REJECTED.
//     3. On reject:
//        - active tuple is NOT modified (previous safe state preserved)
//        - fault_reject_pulse pulses 1 cycle
//        - fault_latched latches 1 (sticky; reject wins over fault_clear)
//        - fault_code / fault_chan record the reason and offending channel
//        - reject_count increments (saturating at 16'hFFFF)
//     4. On accept:
//        - active tuple updates atomically in 1 cycle
//        - commit_ok_pulse pulses 1 cycle
//
// Reset: synchronous active-high. Clears all active tuples (all inserts disabled,
//   all zero-delay bus masks 0), stream regs, send taps, guard FSM, fault flags,
//   and reject_count.  No initial blocks, no #delays, no vendor primitives, no
//   `return` in functions (Yosys/Icarus-12 safe).
//   Synthesis resource/timing numbers: PENDING_MEASUREMENT (AGENTS.md §2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module insert_tap_router #(
    parameter int unsigned N_CH              = 4,
    parameter int unsigned DW                = 24,
    parameter int unsigned ID_W              = 8,
    parameter bit          ALLOW_EXT_SELF_ID = 1'b0,
    parameter int unsigned CHW = (N_CH > 1) ? $clog2(N_CH) : 1
) (
    input  wire logic                  clk,
    input  wire logic                  rst,              // synchronous, active-high

    // Pre-DSP input stream (one beat = N_CH x DW)
    input  wire logic [N_CH*DW-1:0]    pre_in,
    input  wire logic                  pre_valid,
    output wire logic                  pre_ready,

    // Post-pre-tap output stream -> feeds DSP stage input (latency = 1 beat)
    output logic [N_CH*DW-1:0]         dsp_out,
    output logic                       dsp_valid,
    input  wire logic                  dsp_ready,

    // Post-DSP input stream <- comes from DSP stage output
    input  wire logic [N_CH*DW-1:0]    post_in,
    input  wire logic                  post_valid,
    output wire logic                  post_ready,

    // Final output stream -> feeds next stage (latency = 1 beat from post_in)
    output logic [N_CH*DW-1:0]         y_out,
    output logic                       y_valid,
    input  wire logic                  y_ready,

    // External / fabric insert send taps & returns
    output logic [N_CH*DW-1:0]         insert_send_data,
    output logic [N_CH-1:0]            insert_send_valid,
    input  wire logic [N_CH*DW-1:0]    insert_ret_data,
    input  wire logic [N_CH-1:0]       insert_ret_valid,

    // Per-channel Direct-Thru bypass override (1 = force Direct-Thru, delay-matched)
    input  wire logic [N_CH-1:0]       bypass,

    // Guarded single-channel patch commit port
    input  wire logic                  cfg_commit,
    output wire logic                  cfg_ready,
    input  wire logic [CHW-1:0]        cfg_chan,
    input  wire logic                  cfg_insert_en,
    input  wire logic                  cfg_tap_post,     // 0 = Pre-DSP, 1 = Post-DSP
    input  wire logic                  cfg_ext_rt,       // 0 = zero-delay digital, 1 = external RT
    input  wire logic [ID_W-1:0]       cfg_dst_id,
    input  wire logic [ID_W-1:0]       cfg_src_id,
    input  wire logic [N_CH-1:0]       cfg_bus_zd_mask,

    // Fault / guard telemetry
    input  wire logic                  fault_clear,
    output logic                       fault_latched,
    output logic                       fault_reject_pulse,
    output logic [1:0]                 fault_code,
    output logic [CHW-1:0]             fault_chan,
    output logic [15:0]                reject_count,
    output logic                       commit_ok_pulse,

    // Active configuration readback
    output logic [N_CH-1:0]            act_en_o,
    output logic [N_CH-1:0]            act_tap_post_o,
    output logic [N_CH-1:0]            act_ext_rt_o,
    output logic [N_CH*ID_W-1:0]       act_dst_id_o,
    output logic [N_CH*ID_W-1:0]       act_src_id_o
);

  // ---- elaboration guards ----------------------------------------------------
  if (N_CH < 1 || DW < 1 || ID_W < 1) begin : g_bad_params
    insert_tap_router_invalid_parameters u_bad();
  end

  localparam int unsigned STEPW = (N_CH > 1) ? $clog2(N_CH) : 1;
  localparam logic [STEPW-1:0] STEP_LAST = STEPW'(N_CH - 1);

  localparam logic [1:0] FAULT_NONE      = 2'd0;
  localparam logic [1:0] FAULT_SELF_LOOP = 2'd1;
  localparam logic [1:0] FAULT_BUS_CYCLE = 2'd2;

  // ---- active per-channel patch configuration --------------------------------
  logic            act_en       [0:N_CH-1];
  logic            act_tap_post [0:N_CH-1];
  logic            act_ext_rt   [0:N_CH-1];
  logic [ID_W-1:0] act_dst_id   [0:N_CH-1];
  logic [ID_W-1:0] act_src_id   [0:N_CH-1];
  logic [N_CH-1:0] act_bus_zd   [0:N_CH-1];

  always_comb begin
    act_en_o       = '0;
    act_tap_post_o = '0;
    act_ext_rt_o   = '0;
    act_dst_id_o   = '0;
    act_src_id_o   = '0;
    for (int c = 0; c < N_CH; c = c + 1) begin
      act_en_o[c]               = act_en[c];
      act_tap_post_o[c]         = act_tap_post[c];
      act_ext_rt_o[c]           = act_ext_rt[c];
      act_dst_id_o[c*ID_W +: ID_W] = act_dst_id[c];
      act_src_id_o[c*ID_W +: ID_W] = act_src_id[c];
    end
  end

  // ---- guard FSM state -------------------------------------------------------
  logic            chk_busy;
  logic [STEPW-1:0] chk_step;
  logic            chk_self_err;
  logic [CHW-1:0]  cand_chan;
  logic            cand_en;
  logic            cand_tap_post;
  logic            cand_ext_rt;
  logic [ID_W-1:0] cand_dst_id;
  logic [ID_W-1:0] cand_src_id;
  logic [N_CH-1:0] cand_bus_zd;
  logic [N_CH-1:0] reach;

  assign cfg_ready = ~chk_busy;
  wire logic cfg_chan_ok = (int'(cfg_chan) < N_CH);
  wire logic cfg_fire    = cfg_commit & cfg_ready & cfg_chan_ok;

  // ---- incoming commit direct self-loop & 1-hop reachability -----------------
  wire logic cfg_self_err_in = cfg_insert_en
                             & (cfg_dst_id == cfg_src_id)
                             & ((ALLOW_EXT_SELF_ID == 1'b0) | (~cfg_ext_rt));

  logic [N_CH-1:0] init_reach;
  always_comb begin
    init_reach = '0;
    for (int v = 0; v < N_CH; v = v + 1) begin
      if (v == int'(cfg_chan)) begin
        init_reach[v] = cfg_bus_zd_mask[v]
                      | (cfg_insert_en & (~cfg_ext_rt) & (cfg_dst_id == cfg_src_id));
      end else begin
        init_reach[v] = cfg_bus_zd_mask[v]
                      | (cfg_insert_en & (~cfg_ext_rt)
                         & act_en[v] & (~act_ext_rt[v])
                         & (cfg_dst_id == act_src_id[v]));
      end
    end
  end

  // ---- candidate graph adjacency & 1-step BFS relaxation ---------------------
  logic [N_CH-1:0] next_reach;
  logic            bfs_u_en, bfs_u_ext, bfs_u_zd;
  logic            bfs_v_en, bfs_v_ext, bfs_v_zd;
  logic [ID_W-1:0] bfs_u_dst, bfs_v_src;
  logic [N_CH-1:0] bfs_u_bus;
  logic            bfs_e_uv;
  always_comb begin
    bfs_u_en  = 1'b0; bfs_u_ext = 1'b0; bfs_u_zd = 1'b0;
    bfs_v_en  = 1'b0; bfs_v_ext = 1'b0; bfs_v_zd = 1'b0;
    bfs_u_dst = '0;   bfs_v_src = '0;   bfs_u_bus = '0;
    bfs_e_uv  = 1'b0;
    next_reach = reach;

    for (int u = 0; u < N_CH; u = u + 1) begin
      if (u == int'(cand_chan)) begin
        bfs_u_en  = cand_en;
        bfs_u_ext = cand_ext_rt;
        bfs_u_dst = cand_dst_id;
        bfs_u_bus = cand_bus_zd;
      end else begin
        bfs_u_en  = act_en[u];
        bfs_u_ext = act_ext_rt[u];
        bfs_u_dst = act_dst_id[u];
        bfs_u_bus = act_bus_zd[u];
      end
      bfs_u_zd = bfs_u_en & (~bfs_u_ext);

      for (int v = 0; v < N_CH; v = v + 1) begin
        if (v == int'(cand_chan)) begin
          bfs_v_en  = cand_en;
          bfs_v_ext = cand_ext_rt;
          bfs_v_src = cand_src_id;
        end else begin
          bfs_v_en  = act_en[v];
          bfs_v_ext = act_ext_rt[v];
          bfs_v_src = act_src_id[v];
        end
        bfs_v_zd = bfs_v_en & (~bfs_v_ext);
        bfs_e_uv = bfs_u_bus[v] | (bfs_u_zd & bfs_v_zd & (bfs_u_dst == bfs_v_src));
        if (reach[u] & bfs_e_uv) begin
          next_reach[v] = 1'b1;
        end
      end
    end
  end

  // ---- AXI-Stream handshakes (constant 1+1 beat latency in ALL modes) --------
  assign pre_ready  = (~dsp_valid) | dsp_ready;
  assign post_ready = (~y_valid)   | y_ready;

  wire logic pre_fire  = pre_valid  & pre_ready;
  wire logic dsp_fire  = dsp_valid  & dsp_ready;
  wire logic post_fire = post_valid & post_ready;
  wire logic y_fire    = y_valid    & y_ready;

  // ---- Pre-DSP and Post-DSP mux datapath (delay-matched, zero latency shift) -
  logic [N_CH*DW-1:0] dsp_next;
  logic [N_CH*DW-1:0] y_next;
  always_comb begin
    dsp_next = pre_in;
    y_next   = post_in;
    for (int c = 0; c < N_CH; c = c + 1) begin
      if (act_en[c] && (~bypass[c]) && (~act_tap_post[c]) && insert_ret_valid[c]) begin
        dsp_next[c*DW +: DW] = insert_ret_data[c*DW +: DW];
      end else begin
        dsp_next[c*DW +: DW] = pre_in[c*DW +: DW];
      end

      if (act_en[c] && (~bypass[c]) && act_tap_post[c] && insert_ret_valid[c]) begin
        y_next[c*DW +: DW] = insert_ret_data[c*DW +: DW];
      end else begin
        y_next[c*DW +: DW] = post_in[c*DW +: DW];
      end
    end
  end

  // ---- stream registers & send taps ------------------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      dsp_out           <= '0;
      dsp_valid         <= 1'b0;
      y_out             <= '0;
      y_valid           <= 1'b0;
      insert_send_data  <= '0;
      insert_send_valid <= '0;
    end else begin
      if (pre_fire) begin
        dsp_out   <= dsp_next;
        dsp_valid <= 1'b1;
      end else if (dsp_fire) begin
        dsp_valid <= 1'b0;
      end

      if (post_fire) begin
        y_out   <= y_next;
        y_valid <= 1'b1;
      end else if (y_fire) begin
        y_valid <= 1'b0;
      end

      insert_send_valid <= '0;
      for (int c = 0; c < N_CH; c = c + 1) begin
        if (act_en[c]) begin
          if ((~act_tap_post[c]) && pre_fire) begin
            insert_send_data[c*DW +: DW] <= pre_in[c*DW +: DW];
            insert_send_valid[c]         <= 1'b1;
          end else if (act_tap_post[c] && post_fire) begin
            insert_send_data[c*DW +: DW] <= post_in[c*DW +: DW];
            insert_send_valid[c]         <= 1'b1;
          end
        end
      end
    end
  end

  // ---- feedback-loop guard FSM & atomic active-table update ------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      chk_busy           <= 1'b0;
      chk_step           <= '0;
      chk_self_err       <= 1'b0;
      cand_chan          <= '0;
      cand_en            <= 1'b0;
      cand_tap_post      <= 1'b0;
      cand_ext_rt        <= 1'b0;
      cand_dst_id        <= '0;
      cand_src_id        <= '0;
      cand_bus_zd        <= '0;
      reach              <= '0;
      fault_latched      <= 1'b0;
      fault_reject_pulse <= 1'b0;
      fault_code         <= FAULT_NONE;
      fault_chan         <= '0;
      reject_count       <= 16'd0;
      commit_ok_pulse    <= 1'b0;
      for (int c = 0; c < N_CH; c = c + 1) begin
        act_en[c]       <= 1'b0;
        act_tap_post[c] <= 1'b0;
        act_ext_rt[c]   <= 1'b0;
        act_dst_id[c]   <= '0;
        act_src_id[c]   <= '0;
        act_bus_zd[c]   <= '0;
      end
    end else begin
      fault_reject_pulse <= 1'b0;
      commit_ok_pulse    <= 1'b0;

      if (fault_clear) begin
        fault_latched <= 1'b0;
        fault_code    <= FAULT_NONE;
      end

      if (!chk_busy) begin
        if (cfg_fire) begin
          chk_busy      <= 1'b1;
          chk_step      <= '0;
          chk_self_err  <= cfg_self_err_in;
          cand_chan     <= cfg_chan;
          cand_en       <= cfg_insert_en;
          cand_tap_post <= cfg_tap_post;
          cand_ext_rt   <= cfg_ext_rt;
          cand_dst_id   <= cfg_dst_id;
          cand_src_id   <= cfg_src_id;
          cand_bus_zd   <= cfg_bus_zd_mask;
          reach         <= init_reach;
        end
      end else begin
        if (chk_self_err) begin
          // Direct self-loop rejected (reject wins over fault_clear)
          chk_busy           <= 1'b0;
          fault_reject_pulse <= 1'b1;
          fault_latched      <= 1'b1;
          fault_code         <= FAULT_SELF_LOOP;
          fault_chan         <= cand_chan;
          if (reject_count != 16'hFFFF) reject_count <= reject_count + 16'd1;
        end else if (reach[cand_chan]) begin
          // Zero-delay bus/insert cycle rejected (reject wins over fault_clear)
          chk_busy           <= 1'b0;
          fault_reject_pulse <= 1'b1;
          fault_latched      <= 1'b1;
          fault_code         <= FAULT_BUS_CYCLE;
          fault_chan         <= cand_chan;
          if (reject_count != 16'hFFFF) reject_count <= reject_count + 16'd1;
        end else if (chk_step == STEP_LAST) begin
          // Graph proven acyclic across all lengths 1..N_CH: commit atomically
          chk_busy                   <= 1'b0;
          commit_ok_pulse            <= 1'b1;
          act_en[cand_chan]          <= cand_en;
          act_tap_post[cand_chan]    <= cand_tap_post;
          act_ext_rt[cand_chan]      <= cand_ext_rt;
          act_dst_id[cand_chan]      <= cand_dst_id;
          act_src_id[cand_chan]      <= cand_src_id;
          act_bus_zd[cand_chan]      <= cand_bus_zd;
        end else begin
          reach    <= next_reach;
          chk_step <= chk_step + 1'b1;
        end
      end
    end
  end

`ifdef FORMAL
`ifndef INSERT_TAP_ROUTER_NO_FORMAL
`include "insert_tap_router_formal.sv"
`endif
`endif

endmodule

`default_nettype wire
