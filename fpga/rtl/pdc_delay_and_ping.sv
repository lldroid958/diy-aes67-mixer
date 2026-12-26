// -----------------------------------------------------------------------------
// pdc_delay_and_ping -- Per-Channel BRAM Alignment Delay, Opt-In/Capped Per-Bus
//   PDC, and User-Triggered Fabric "Ping Insert" Engine.
//
// References:
//   docs/11-fpga-dsp-architecture.md Sec. 4 (Insert Ping & Automatic Delay Comp)
//   docs/13-fpga-dsp-rtl-acceptance-standards.md (Gate A1/A2, Sec. 8 conventions)
//   fpga/golden/contracts/pdc_delay_ping.yaml (frozen_gate_a1_passed)
//   fpga/golden/pdc_delay_ping/pdc_delay_ping_model.py (bit-exact Tier-1 oracle)
//
// Architecture:
//   * Single synchronous clock domain `clk`, synchronous active-high `rst`.
//   * Per-channel inferred Block RAM (`(* ram_style = "block" *)`), depth
//     MAX_DELAY (default 1024 = 21.333 ms @ 48 kHz, 10.667 ms @ 96 kHz),
//     DATA_W = 24 (Q1.23 signed, symmetric [-SYM_MAX, +SYM_MAX]).
//     True-dual-port READ_FIRST access (Port A read tap A / write x_clamped,
//     Port B read tap B) supports delays 0..MAX_DELAY inclusive with d==0 bypass
//     and d==MAX_DELAY read-before-write. `fill_cnt` gates unwritten taps to 0
//     so NO memory reset loop is needed (preserves Artix-7 RAMB36E1 inference
//     while guaranteeing zero X-leakage in 4-state simulation).
//   * 2-clk pipelined datapath (100% throughput, 1 sample/clk capable):
//       Stage 1 (on sample_en): clamp input, compute tap addresses & crossfade
//         pos_use, read BRAM, write x_clamped, advance Ping FSM.
//       Stage 2 (next clk): mux bypass/zero/RAM, complementary dual-tap linear
//         crossfade with SINGLE round-to-nearest (ties +inf) site + symmetric
//         clamp, force 0 if ping-muted, assert out_valid.
//     Algorithmic base latency = 0 samples (d_i = 0 => y[n] == clamp(x[n])).
//   * PDC: L_i = L_internal[i] + L_insert[i] (lossless LAT_W = DELAY_W + 1).
//     L_max = max over channels with pdc_ch_en[i] == 1 (else 0).
//     D_i = clamp(clamp(L_max - L_i, 0, min(pdc_cap, MAX_DELAY)) + d_manual[i],
//                 0, MAX_DELAY) when pdc_bus_en && pdc_ch_en[i], else
//     clamp(d_manual[i], 0, MAX_DELAY).
//   * Ping Insert (user-triggered soundcheck only, per channel):
//     P_IDLE -> P_SEND (1-sample PING_IMPULSE_AMP on insert_send_out) ->
//     P_WAIT (0 on insert_send_out, checks |insert_return_in| > ping_thresh,
//     latches ping_cnt with 1-sample resolution = 20.833 us @ 48 kHz).
//     ping_mute == 1 forces downstream audio_out[c] to exact 0 throughout
//     P_SEND and P_WAIT. ping_abort dominates; abort and timeout preserve prior
//     valid ping_latency and ping_valid.
//
// Synthesis resource/timing: PENDING_MEASUREMENT (AGENTS.md Sec. 2.1).
// Coding standards: Pure SV-2012; Icarus 12.0, Verilator -Wall, Yosys, Vivado
//   safe (zero vendor primitives, no initial blocks, no #delays, no `return` in
//   functions, flat packed module ports).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none

module pdc_delay_and_ping #(
    parameter int unsigned N_CH                 = 32,
    parameter int unsigned DATA_W               = 24,
    parameter int unsigned MAX_DELAY            = 1024,
    parameter int unsigned XFADE_SHIFT          = 3,
    parameter int unsigned PING_TIMEOUT_SAMPLES = MAX_DELAY,
    parameter logic signed [DATA_W-1:0] PING_IMPULSE_AMP = 24'sh400000,
    // Derived boundary widths (do not override)
    parameter int unsigned DELAY_W              = $clog2(MAX_DELAY + 1),
    parameter int unsigned LAT_W                = DELAY_W + 1
) (
    input  wire  logic                                 clk,
    input  wire  logic                                 rst,
    input  wire  logic                                 sample_en,

    // Audio sample stream (ch 0 in LSBs)
    input  wire  logic [N_CH*DATA_W-1:0]               audio_in,
    output logic       [N_CH*DATA_W-1:0]               audio_out,
    output logic                                       out_valid,
    output logic       [N_CH-1:0]                      in_sat_flag,
    output logic       [N_CH-1:0]                      sat_flag,

    // Opt-in / capped per-bus & per-channel PDC configuration (runtime)
    input  wire  logic                                 pdc_bus_en,
    input  wire  logic [N_CH-1:0]                      pdc_ch_en,
    input  wire  logic [DELAY_W-1:0]                   pdc_cap,
    input  wire  logic [N_CH*DELAY_W-1:0]              l_internal,
    input  wire  logic [N_CH-1:0]                      insert_lat_use_ext,
    input  wire  logic [N_CH*DELAY_W-1:0]              ext_insert_latency,
    input  wire  logic [N_CH*DELAY_W-1:0]              d_manual,

    // PDC & crossfade telemetry (ch 0 in LSBs)
    output logic       [LAT_W-1:0]                     group_l_max,
    output logic       [N_CH*DELAY_W-1:0]              target_delay,
    output logic       [N_CH*DELAY_W-1:0]              active_delay,
    output logic       [N_CH-1:0]                      pdc_clamped,
    output logic       [N_CH-1:0]                      xfade_active,
    output logic       [N_CH*(XFADE_SHIFT+1)-1:0]      xfade_pos,

    // User-triggered fabric "Ping Insert" interface (per channel)
    input  wire  logic [N_CH-1:0]                      ping_start,
    input  wire  logic [N_CH-1:0]                      ping_abort,
    input  wire  logic [DATA_W-1:0]                    ping_thresh,
    input  wire  logic [N_CH*DATA_W-1:0]               insert_return_in,
    output logic       [N_CH*DATA_W-1:0]               insert_send_out,
    output logic       [N_CH-1:0]                      ping_busy,
    output logic       [N_CH-1:0]                      ping_mute,
    output logic       [N_CH-1:0]                      ping_done,
    output logic       [N_CH-1:0]                      ping_timeout,
    output logic       [N_CH-1:0]                      ping_valid,
    output logic       [N_CH*DELAY_W-1:0]              ping_latency
);

  localparam int unsigned ADDR_W   = $clog2(MAX_DELAY);
  localparam int unsigned POS_W    = XFADE_SHIFT + 1;
  localparam int unsigned N_XFADE  = (1 << XFADE_SHIFT);
  localparam int unsigned MIX_W    = DATA_W + XFADE_SHIFT + 3;

  localparam logic [DELAY_W-1:0] MAX_DELAY_D = DELAY_W'(MAX_DELAY);
  localparam logic [LAT_W-1:0]   MAX_DELAY_L = LAT_W'(MAX_DELAY);
  localparam logic [DELAY_W-1:0] TIMEOUT_D   = DELAY_W'(PING_TIMEOUT_SAMPLES);
  localparam logic [POS_W-1:0]   POS_N       = POS_W'(N_XFADE);

  localparam logic signed [DATA_W-1:0] RAW_MIN = {1'b1, {(DATA_W-1){1'b0}}};
  localparam logic signed [DATA_W-1:0] SYM_MAX = {1'b0, {(DATA_W-1){1'b1}}};
  localparam logic signed [DATA_W-1:0] SYM_MIN = -SYM_MAX;
  localparam logic signed [MIX_W-1:0]  RND_HALF =
      MIX_W'(1) <<< (XFADE_SHIFT - 1);

  localparam logic [1:0] TAP_ZERO   = 2'd0;
  localparam logic [1:0] TAP_BYPASS = 2'd1;
  localparam logic [1:0] TAP_RAM    = 2'd2;

  localparam logic [1:0] P_IDLE = 2'd0;
  localparam logic [1:0] P_SEND = 2'd1;
  localparam logic [1:0] P_WAIT = 2'd2;

  // ---- elaboration guards ---------------------------------------------------
  if (N_CH < 1 || DATA_W < 4 || MAX_DELAY < 2 || (MAX_DELAY & (MAX_DELAY - 1)) != 0
      || XFADE_SHIFT < 1 || PING_TIMEOUT_SAMPLES < 1 || PING_TIMEOUT_SAMPLES > MAX_DELAY
      || DELAY_W != $clog2(MAX_DELAY + 1) || LAT_W != DELAY_W + 1
      || PING_IMPULSE_AMP == RAW_MIN)
  begin : g_param_error
    pdc_delay_and_ping_invalid_parameters u_bad();
  end

  // ---- exact linear crossfade + single round site + symmetric clamp ---------
  // Returns {sat_bit, clamped_sample}. No `return` (Yosys/Icarus SV-2012 safe).
  // Wrap every sign-extending concat in $signed() (IEEE 1800 concats are unsigned!).
  function automatic logic [DATA_W:0] mix_clamp(
      input logic signed [DATA_W-1:0] ta,
      input logic signed [DATA_W-1:0] tb,
      input logic [POS_W-1:0]         pos
  );
    logic signed [POS_W:0]   wa, wb;
    logic signed [MIX_W-1:0] ta_ext, tb_ext, wa_ext, wb_ext;
    logic signed [MIX_W-1:0] ma, mb, mix, shifted;
    logic signed [MIX_W-1:0] sym_max_ext, sym_min_ext;
    logic signed [DATA_W-1:0] out_v;
    logic sat_b;
    begin
      wa          = $signed({1'b0, POS_N}) - $signed({1'b0, pos});
      wb          = $signed({1'b0, pos});
      ta_ext      = $signed({{(MIX_W-DATA_W){ta[DATA_W-1]}}, ta});
      tb_ext      = $signed({{(MIX_W-DATA_W){tb[DATA_W-1]}}, tb});
      wa_ext      = $signed({{(MIX_W-(POS_W+1)){wa[POS_W]}}, wa});
      wb_ext      = $signed({{(MIX_W-(POS_W+1)){wb[POS_W]}}, wb});
      sym_max_ext = $signed({{(MIX_W-DATA_W){SYM_MAX[DATA_W-1]}}, SYM_MAX});
      sym_min_ext = $signed({{(MIX_W-DATA_W){SYM_MIN[DATA_W-1]}}, SYM_MIN});
      ma          = ta_ext * wa_ext;
      mb          = tb_ext * wb_ext;
      mix         = ma + mb;
      shifted     = $signed(mix + RND_HALF) >>> XFADE_SHIFT;
      if (shifted > sym_max_ext) begin
        out_v = SYM_MAX;
        sat_b = 1'b1;
      end else if (shifted < sym_min_ext) begin
        out_v = SYM_MIN;
        sat_b = 1'b1;
      end else begin
        out_v = shifted[DATA_W-1:0];
        sat_b = 1'b0;
      end
      mix_clamp = {sat_b, out_v};
    end
  endfunction

  // ---- shared BRAM write pointer & unwritten-slot fill counter --------------
  logic [ADDR_W-1:0]  wr_ptr;
  logic [DELAY_W-1:0] fill_cnt;
  logic               s1_valid;

  always_ff @(posedge clk) begin
    if (rst) begin
      wr_ptr    <= {ADDR_W{1'b0}};
      fill_cnt  <= {DELAY_W{1'b0}};
      s1_valid  <= 1'b0;
      out_valid <= 1'b0;
    end else begin
      s1_valid  <= sample_en;
      out_valid <= s1_valid;
      if (sample_en) begin
        wr_ptr <= wr_ptr + {{(ADDR_W-1){1'b0}}, 1'b1};
        if (fill_cnt < MAX_DELAY_D)
          fill_cnt <= fill_cnt + {{(DELAY_W-1){1'b0}}, 1'b1};
      end
    end
  end

  // ---- unpacked per-channel config / state / telemetry ----------------------
  logic [DELAY_W-1:0] l_int_ch      [0:N_CH-1];
  logic [DELAY_W-1:0] ext_ins_ch    [0:N_CH-1];
  logic [DELAY_W-1:0] d_man_ch      [0:N_CH-1];
  logic [DELAY_W-1:0] ping_lat_ch   [0:N_CH-1];
  logic [DELAY_W-1:0] l_ins_ch      [0:N_CH-1];
  logic [LAT_W-1:0]   l_tot_ch      [0:N_CH-1];
  logic [DELAY_W-1:0] auto_d_ch     [0:N_CH-1];
  logic [LAT_W-1:0]   sum_d_ch      [0:N_CH-1];
  logic [DELAY_W-1:0] tgt_d_comb    [0:N_CH-1];
  logic [DELAY_W-1:0] cur_delay_q   [0:N_CH-1];
  logic [DELAY_W-1:0] tgt_delay_q   [0:N_CH-1];
  logic [POS_W-1:0]   xfade_pos_q   [0:N_CH-1];
  logic [1:0]         ping_state_q  [0:N_CH-1];
  logic [DELAY_W-1:0] ping_cnt_q    [0:N_CH-1];

  logic [DELAY_W-1:0] eff_cap;
  assign eff_cap = (pdc_cap <= MAX_DELAY_D) ? pdc_cap : MAX_DELAY_D;

  // Unpack runtime PDC inputs & form lossless L_i = L_internal + L_insert
  always_comb begin
    for (int i = 0; i < N_CH; i = i + 1) begin
      l_int_ch[i]   = l_internal[i*DELAY_W +: DELAY_W];
      ext_ins_ch[i] = ext_insert_latency[i*DELAY_W +: DELAY_W];
      d_man_ch[i]   = d_manual[i*DELAY_W +: DELAY_W];
      l_ins_ch[i]   = insert_lat_use_ext[i] ? ext_ins_ch[i] : ping_lat_ch[i];
      l_tot_ch[i]   = {1'b0, l_int_ch[i]} + {1'b0, l_ins_ch[i]};
    end
  end

  // Group L_max over pdc_ch_en channels (0 if none enabled)
  always_comb begin
    group_l_max = {LAT_W{1'b0}};
    for (int i = 0; i < N_CH; i = i + 1) begin
      if (pdc_ch_en[i] && (l_tot_ch[i] > group_l_max))
        group_l_max = l_tot_ch[i];
    end
  end

  // ---- per-channel BRAM delay line, PDC, crossfader, and ping FSM -----------
  genvar ch;
  generate
    for (ch = 0; ch < N_CH; ch = ch + 1) begin : g_ch
      // Per-channel opt-in / capped PDC computation (zero overflow)
      logic [LAT_W-1:0] diff_l;
      logic             raw_clamp;
      always_comb begin
        diff_l       = {LAT_W{1'b0}};
        raw_clamp    = 1'b0;
        auto_d_ch[ch] = {DELAY_W{1'b0}};
        if (pdc_bus_en && pdc_ch_en[ch]) begin
          diff_l = (group_l_max >= l_tot_ch[ch]) ? (group_l_max - l_tot_ch[ch]) : {LAT_W{1'b0}};
          if (diff_l > {1'b0, eff_cap}) begin
            auto_d_ch[ch] = eff_cap;
            raw_clamp     = 1'b1;
          end else begin
            auto_d_ch[ch] = diff_l[DELAY_W-1:0];
          end
        end
        sum_d_ch[ch] = {1'b0, auto_d_ch[ch]} + {1'b0, d_man_ch[ch]};
        if (sum_d_ch[ch] > MAX_DELAY_L) begin
          tgt_d_comb[ch]  = MAX_DELAY_D;
          pdc_clamped[ch] = 1'b1;
        end else begin
          tgt_d_comb[ch]  = sum_d_ch[ch][DELAY_W-1:0];
          pdc_clamped[ch] = raw_clamp;
        end
      end

      assign target_delay[ch*DELAY_W +: DELAY_W] = tgt_d_comb[ch];
      assign active_delay[ch*DELAY_W +: DELAY_W] = cur_delay_q[ch];
      assign xfade_pos[ch*POS_W +: POS_W]        = xfade_pos_q[ch];
      assign ping_busy[ch]                       = (ping_state_q[ch] != P_IDLE);
      assign ping_mute[ch]                       = (ping_state_q[ch] != P_IDLE);
      assign ping_latency[ch*DELAY_W +: DELAY_W] = ping_lat_ch[ch];

      // Inferred Artix-7 TDP READ_FIRST Block RAM (no reset loop on array!)
      (* ram_style = "block" *) logic signed [DATA_W-1:0] mem [0:MAX_DELAY-1];

      logic signed [DATA_W-1:0] x_raw, x_cl, ret_raw;
      logic                     x_sat;
      logic [DATA_W-1:0]        ret_abs;

      logic [DELAY_W-1:0]       d_a, d_b, next_cur_d, next_tgt_d;
      logic [ADDR_W-1:0]        rd_addr_a, rd_addr_b;
      logic                     next_xf_act;
      logic [POS_W-1:0]         pos_use, next_xf_pos;
      logic [1:0]               tap_a_mode, tap_b_mode;

      // Stage 1 pipeline registers
      logic signed [DATA_W-1:0] s1_tap_a_q, s1_tap_b_q, s1_x_cur_q;
      logic [1:0]               s1_tap_a_mode_q, s1_tap_b_mode_q;
      logic [POS_W-1:0]         s1_xfade_pos_q;
      logic                     s1_ping_mute_q;

      // Stage 2 combinational mux + mix result
      logic signed [DATA_W-1:0] mux_a, mux_b;
      logic [DATA_W:0]          mix_res;

      assign x_raw   = audio_in[ch*DATA_W +: DATA_W];
      assign x_sat   = (x_raw == RAW_MIN);
      assign x_cl    = x_sat ? SYM_MIN : x_raw;
      assign ret_raw = insert_return_in[ch*DATA_W +: DATA_W];
      assign ret_abs = ret_raw[DATA_W-1]
                       ? ((~ret_raw) + {{(DATA_W-1){1'b0}}, 1'b1})
                       : ret_raw;

      // Crossfade tap schedule & next state (combinational, default-assigned)
      always_comb begin
        d_a         = cur_delay_q[ch];
        d_b         = cur_delay_q[ch];
        pos_use     = {POS_W{1'b0}};
        next_cur_d  = cur_delay_q[ch];
        next_tgt_d  = tgt_delay_q[ch];
        next_xf_act = xfade_active[ch];
        next_xf_pos = xfade_pos_q[ch];
        tap_a_mode  = TAP_ZERO;
        tap_b_mode  = TAP_ZERO;
        rd_addr_a   = {ADDR_W{1'b0}};
        rd_addr_b   = {ADDR_W{1'b0}};

        if (!xfade_active[ch]) begin
          if (tgt_d_comb[ch] != cur_delay_q[ch]) begin
            d_a         = cur_delay_q[ch];
            d_b         = tgt_d_comb[ch];
            pos_use     = {{(POS_W-1){1'b0}}, 1'b1};
            next_tgt_d  = tgt_d_comb[ch];
            next_xf_act = 1'b1;
            next_xf_pos = {{(POS_W-1){1'b0}}, 1'b1};
          end else begin
            d_a     = cur_delay_q[ch];
            d_b     = cur_delay_q[ch];
            pos_use = {POS_W{1'b0}};
          end
        end else begin
          d_a     = cur_delay_q[ch];
          d_b     = tgt_delay_q[ch];
          pos_use = xfade_pos_q[ch] + {{(POS_W-1){1'b0}}, 1'b1};
          if (pos_use >= POS_N) begin
            next_cur_d  = tgt_delay_q[ch];
            next_xf_act = 1'b0;
            next_xf_pos = {POS_W{1'b0}};
          end else begin
            next_xf_pos = pos_use;
          end
        end

        if (d_a == {DELAY_W{1'b0}})      tap_a_mode = TAP_BYPASS;
        else if (d_a > fill_cnt)         tap_a_mode = TAP_ZERO;
        else                             tap_a_mode = TAP_RAM;

        if (d_b == {DELAY_W{1'b0}})      tap_b_mode = TAP_BYPASS;
        else if (d_b > fill_cnt)         tap_b_mode = TAP_ZERO;
        else                             tap_b_mode = TAP_RAM;

        rd_addr_a = wr_ptr - d_a[ADDR_W-1:0];
        rd_addr_b = wr_ptr - d_b[ADDR_W-1:0];
      end

      // Stage 1: BRAM TDP read-first + crossfade & ping state updates
      always_ff @(posedge clk) begin
        if (rst) begin
          cur_delay_q[ch]                     <= {DELAY_W{1'b0}};
          tgt_delay_q[ch]                     <= {DELAY_W{1'b0}};
          xfade_active[ch]                    <= 1'b0;
          xfade_pos_q[ch]                     <= {POS_W{1'b0}};
          s1_tap_a_q                          <= {DATA_W{1'b0}};
          s1_tap_b_q                          <= {DATA_W{1'b0}};
          s1_x_cur_q                          <= {DATA_W{1'b0}};
          s1_tap_a_mode_q                     <= TAP_ZERO;
          s1_tap_b_mode_q                     <= TAP_ZERO;
          s1_xfade_pos_q                      <= {POS_W{1'b0}};
          s1_ping_mute_q                      <= 1'b0;
          in_sat_flag[ch]                     <= 1'b0;
          ping_state_q[ch]                    <= P_IDLE;
          ping_cnt_q[ch]                      <= {DELAY_W{1'b0}};
          ping_lat_ch[ch]                     <= {DELAY_W{1'b0}};
          ping_valid[ch]                      <= 1'b0;
          ping_timeout[ch]                    <= 1'b0;
          ping_done[ch]                       <= 1'b0;
          insert_send_out[ch*DATA_W +: DATA_W] <= {DATA_W{1'b0}};
        end else begin
          in_sat_flag[ch] <= 1'b0;
          ping_done[ch]   <= 1'b0;

          if (sample_en) begin
            // BRAM read-first (returns old value if rd_addr == wr_ptr)
            s1_tap_a_q      <= mem[rd_addr_a];
            s1_tap_b_q      <= mem[rd_addr_b];
            mem[wr_ptr]     <= x_cl;

            s1_x_cur_q      <= x_cl;
            s1_tap_a_mode_q <= tap_a_mode;
            s1_tap_b_mode_q <= tap_b_mode;
            s1_xfade_pos_q  <= pos_use;
            s1_ping_mute_q  <= (ping_state_q[ch] != P_IDLE);
            in_sat_flag[ch] <= x_sat;

            cur_delay_q[ch]  <= next_cur_d;
            tgt_delay_q[ch]  <= next_tgt_d;
            xfade_active[ch] <= next_xf_act;
            xfade_pos_q[ch]  <= next_xf_pos;

            // Ping Insert FSM (sample_en domain, abort dominant)
            if (ping_abort[ch]) begin
              ping_state_q[ch]                    <= P_IDLE;
              ping_cnt_q[ch]                      <= {DELAY_W{1'b0}};
              ping_timeout[ch]                    <= 1'b0;
              insert_send_out[ch*DATA_W +: DATA_W] <= x_cl;
            end else begin
              case (ping_state_q[ch])
                P_IDLE: begin
                  insert_send_out[ch*DATA_W +: DATA_W] <= x_cl;
                  if (ping_start[ch]) begin
                    ping_state_q[ch] <= P_SEND;
                    ping_cnt_q[ch]   <= {DELAY_W{1'b0}};
                    ping_timeout[ch] <= 1'b0;
                  end
                end
                P_SEND: begin
                  insert_send_out[ch*DATA_W +: DATA_W] <= PING_IMPULSE_AMP;
                  ping_cnt_q[ch]                       <= {DELAY_W{1'b0}};
                  ping_state_q[ch]                     <= P_WAIT;
                end
                P_WAIT: begin
                  insert_send_out[ch*DATA_W +: DATA_W] <= {DATA_W{1'b0}};
                  if (ret_abs > ping_thresh) begin
                    ping_lat_ch[ch]  <= ping_cnt_q[ch];
                    ping_valid[ch]   <= 1'b1;
                    ping_timeout[ch] <= 1'b0;
                    ping_done[ch]    <= 1'b1;
                    ping_state_q[ch] <= P_IDLE;
                    ping_cnt_q[ch]   <= {DELAY_W{1'b0}};
                  end else if (ping_cnt_q[ch] >= TIMEOUT_D) begin
                    ping_timeout[ch] <= 1'b1;
                    ping_state_q[ch] <= P_IDLE;
                    ping_cnt_q[ch]   <= {DELAY_W{1'b0}};
                  end else begin
                    ping_cnt_q[ch] <= ping_cnt_q[ch] + {{(DELAY_W-1){1'b0}}, 1'b1};
                  end
                end
                default: begin
                  ping_state_q[ch]                    <= P_IDLE;
                  ping_cnt_q[ch]                      <= {DELAY_W{1'b0}};
                  insert_send_out[ch*DATA_W +: DATA_W] <= {DATA_W{1'b0}};
                end
              endcase
            end
          end else begin
            // Capture between-sample ping_start / ping_abort pulses
            if (ping_abort[ch]) begin
              ping_state_q[ch] <= P_IDLE;
              ping_cnt_q[ch]   <= {DELAY_W{1'b0}};
              ping_timeout[ch] <= 1'b0;
            end else if (ping_start[ch] && (ping_state_q[ch] == P_IDLE)) begin
              ping_state_q[ch] <= P_SEND;
              ping_cnt_q[ch]   <= {DELAY_W{1'b0}};
              ping_timeout[ch] <= 1'b0;
            end
          end
        end
      end

      // Stage 2: tap mux, complementary crossfade mix, downstream mute
      always_comb begin
        mux_a   = {DATA_W{1'b0}};
        mux_b   = {DATA_W{1'b0}};
        mix_res = {(DATA_W+1){1'b0}};
        if (s1_tap_a_mode_q == TAP_BYPASS)    mux_a = s1_x_cur_q;
        else if (s1_tap_a_mode_q == TAP_RAM)  mux_a = s1_tap_a_q;
        if (s1_tap_b_mode_q == TAP_BYPASS)    mux_b = s1_x_cur_q;
        else if (s1_tap_b_mode_q == TAP_RAM)  mux_b = s1_tap_b_q;
        mix_res = mix_clamp(mux_a, mux_b, s1_xfade_pos_q);
      end

      always_ff @(posedge clk) begin
        if (rst) begin
          audio_out[ch*DATA_W +: DATA_W] <= {DATA_W{1'b0}};
          sat_flag[ch]                   <= 1'b0;
        end else if (s1_valid) begin
          if (s1_ping_mute_q) begin
            audio_out[ch*DATA_W +: DATA_W] <= {DATA_W{1'b0}};
            sat_flag[ch]                   <= 1'b0;
          end else begin
            audio_out[ch*DATA_W +: DATA_W] <= mix_res[DATA_W-1:0];
            sat_flag[ch]                   <= mix_res[DATA_W];
          end
        end
      end
    end
  endgenerate

`ifdef FORMAL
  `include "pdc_delay_and_ping_formal.sv"
`endif

endmodule

`default_nettype wire
