// -----------------------------------------------------------------------------
// pcie_insert_wrapper — Phase 1 PCIe Gen2 x1 VST3 insert wrapper (GAP-11).
//                       32x32 @ 96 kHz (+ 48 kHz compatibility), fabric-side
//                       AXI-Stream + clean DMA block interface (XDMA-ready).
//
// Contract : fpga/golden/contracts/pcie_insert_wrapper.yaml (frozen_gate_a1_passed;
//            Tier-1: RTL vs pcie_insert_bit_accurate, BIT-EXACT, 0 tolerance)
// Oracle   : fpga/golden/pcie_insert/pcie_insert_model.py :: pcie_insert_bit_accurate
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md (Gate A2/B1, §4 LTI +
//            Time-Varying Control), docs/14 (GAP-11 architecture).
//
// Numerics (must match pcie_insert_bit_accurate bit-for-bit):
//   data Q1.23 (24-bit signed, symmetric +/-8388607), watchdog fade Q2.30
//   (a_q in [0, 2^30]; 0 = pure WET, 2^30 = pure DRY; wet gain = 2^30 - a_q
//   EXACT integer complement). Product Q1.23 x Q2.30 -> Q3.53 EXACT (56-bit),
//   round-to-nearest (ties toward +inf) >>15 -> Q9.38 per-product site;
//   accumulator Q9.38 (48-bit == DSP48E1 P width, EXACT 2-term sum, |acc| <
//   2^39 << 2^47, order-independent, no intermediate saturation). SINGLE
//   output rounding site >>15, symmetric saturate +/-8388607. Unity is
//   STRUCTURAL: a_q == 0 / 2^30 makes the full mix an EXACT wire (the +2^14
//   rounding residue vanishes at the endpoints), so no bypass mux is needed.
//   round_nearest(v, s) == (v + (1<<(s-1))) >>> s  [arithmetic shift = floor].
//   ramp_word(a0,a1,k,R) == a0 + floor((2*(a1-a0)*k + R) / (2R))  (ties +inf,
//   exact endpoint at k == R), identical to the model div_round_nearest.
//
// Sample-index timing (Tier-1 aligns by SAMPLE INDEX, never wall-clock):
//   One accepted input beat = one sample index n (counter smp_cnt). Output
//   beat n is registered at the acceptance edge of input frame n and equals
//   model y_q[n]: algorithmic latency EXACTLY L = 20 samples (dry line +
//   paced wet playout), samples n < 20 are EXACT zero (reset-to-zero line,
//   wet hold 0). Additive RTL latency = 1 clk cycle (output register) with
//   NO sample-index shift. TX block b = x_q[8b:8b+8] EXACTLY; playout of
//   block b starts at sample 8b+20 EXACTLY; on-time iff RX words land at
//   sample arr < 8b+20 (strict) => deadline window L-B = 12 samples.
//
// Reset: synchronous ACTIVE-HIGH (repo convention, tdm_crossbar precedent).
//   Pure synthesizable SystemVerilog-2012, no vendor primitives.
//   Synthesis resource/timing: PENDING (AGENTS §2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module pcie_insert_wrapper #(
    parameter int unsigned N_CH          = 32,     // pilot 32x32; 4 for fast sim
    parameter int unsigned B             = 8,      // DMA block samples (frozen)
    parameter int unsigned L             = 20,     // EXACT wet latency samples
    parameter int unsigned DRY_L         = 20,     // dry-align line (== L)
    parameter int unsigned R             = 4,      // watchdog crossfade samples
    parameter int unsigned DATA_BITS     = 24,     // LOCKED: Q1.23
    parameter int unsigned DMA_WORD_BITS = 32,     // LOCKED: 24-in-32 pack
    parameter int unsigned FADE_FRAC     = 30,     // LOCKED: Q2.30
    parameter int unsigned ACC_FRAC      = 38,     // LOCKED: Q9.38
    parameter int unsigned RX_SLOTS      = 4,      // fabric staging slots (>=4, pow2)
    parameter int unsigned RX_SEQ_BITS   = 16,     // DMA block sequence id width
    parameter int unsigned FS_HZ         = 48000   // metadata (Phase 2: 96000)
) (
    input  wire  logic clk,
    input  wire  logic rst,                              // synchronous, active-high

    // AXI-Stream slave — one beat = one full Q1.23 sample frame (c0 = LSBs)
    input  wire  logic [N_CH*24-1:0] x_in,
    input  wire  logic               x_valid,
    output wire  logic               x_ready,

    // AXI-Stream master — one beat = one full Q1.23 frame, latency = L samples
    output logic [N_CH*24-1:0]       y_out,
    output logic [N_CH-1:0]          sat_flag,           // per-ch pulse, qual. y_valid
    output logic                     y_valid,
    input  wire  logic               y_ready,

    // DMA TX (fabric -> host): one beat = one sample, N_CH left-justified words
    output logic [N_CH*32-1:0]       dma_tx_data,
    output logic [((B>1)?$clog2(B):1)-1:0] dma_tx_smp,   // 0..B-1 within block
    output logic [RX_SEQ_BITS-1:0]   dma_tx_blk,         // block id (mod 2^SEQW)
    output logic                     dma_tx_last,        // final sample of block
    output logic                     dma_tx_valid,
    input  wire  logic               dma_tx_ready,

    // DMA RX (host -> fabric): word-serial, channel-major, seq-tagged blocks
    input  wire  logic [31:0]        dma_rx_data,
    input  wire  logic               dma_rx_sat,         // host word-formation clamp flag
    input  wire  logic [RX_SEQ_BITS-1:0] dma_rx_seq,     // block id, stable per block
    input  wire  logic               dma_rx_last,        // final word of block
    input  wire  logic               dma_rx_valid,
    output wire  logic               dma_rx_ready,

    // Watchdog telemetry (registered, aligned with the y_out beat)
    output logic [1:0]               wd_state,           // WET/TO_DRY/DRY/TO_WET
    output logic [31:0]              wd_a_q,             // Q2.30 fade word a_q[i]
    output logic                     miss_pulse,         // missed deadline at boundary
    output logic                     recov_pulse,        // recovery start at boundary
    output logic                     dma_rx_discard      // accepted restart or rejected complete RX block
);

  // ---- contract-locked formats ----------------------------------------------
  localparam int DATA_FRAC  = DATA_BITS - 1;          // 23
  localparam int DW         = DATA_BITS;              // 24
  localparam int WW         = DMA_WORD_BITS;          // 32
  localparam int WS         = WW - DW;                // 8 (left-justify shift)
  localparam int PROD_SHIFT = DATA_FRAC + FADE_FRAC - ACC_FRAC;  // 15
  localparam int OUT_SHIFT  = ACC_FRAC - DATA_FRAC;   // 15
  localparam int AW         = ACC_FRAC + 10;          // 48 (Q9.38)
  localparam int W          = 56;                     // exact Q3.53 product domain
  localparam int DEADLINE   = L - B;                  // 12-sample return window
  localparam int SMPW       = 32;                     // sample counter (wraps @2^32)
  localparam int BLKW       = 32;                     // block counter
  localparam int SEQW       = RX_SEQ_BITS;
  localparam int JW         = (B > 1) ? $clog2(B) : 1;
  localparam int KW         = (R > 1) ? $clog2(R) : 1;
  localparam int SW         = (RX_SLOTS > 1) ? $clog2(RX_SLOTS) : 1;
  localparam int NW         = N_CH * B;               // words per RX block
  localparam int RXW        = (NW > 1) ? $clog2(NW) : 1;
  localparam int DPW        = (DRY_L > 1) ? $clog2(DRY_L) : 1;
  localparam int RW         = 34 + KW;                // ramp numerator domain
  localparam int DEN        = 2 * R;                  // constant divisor (>0)

  typedef logic signed [W-1:0]  wide_t;
  typedef logic signed [RW-1:0] ramp_t;

  localparam wide_t W_ONE  = {{(W-1){1'b0}}, 1'b1};
  localparam wide_t DMAX_W = (W_ONE <<< DATA_FRAC) - W_ONE;   // 8388607
  localparam wide_t DMIN_W = -DMAX_W;
  localparam wide_t PHALF  = W_ONE <<< (PROD_SHIFT - 1);      // 1<<14
  localparam wide_t OHALF  = W_ONE <<< (OUT_SHIFT - 1);       // 1<<14
  localparam ramp_t R_W    = RW'(R);
  localparam logic [31:0] UNITY = 32'd1 << FADE_FRAC;         // 2^30

  localparam logic [1:0] WET = 2'd0, TO_DRY = 2'd1, DRY = 2'd2, TO_WET = 2'd3;
  localparam logic [JW-1:0]  J_LAST  = JW'(B - 1);
  localparam logic [KW-1:0]  K_END   = KW'(R - 1);
  localparam logic [RXW-1:0] RX_LAST = RXW'(NW - 1);
  localparam logic [DPW-1:0] D_LAST  = DPW'(DRY_L - 1);

  // ---- elaboration guards ----------------------------------------------------
  if (DATA_BITS != 24 || DMA_WORD_BITS != 32 || FADE_FRAC != 30 || ACC_FRAC != 38
      || DRY_L != L || R < 1 || R > B || L <= B || N_CH < 1 || B < 2
      || RX_SLOTS < 4 || (RX_SLOTS & (RX_SLOTS-1)) != 0 || SEQW < 4)
  begin : g_contract_violation
    pcie_insert_wrapper_parameters_violate_frozen_contract u_bad();
  end

  // ---- exact floor division by the CONSTANT 2*R (== Python //) --------------
  function automatic ramp_t ramp_div(input ramp_t num);
    ramp_t t, r;
    begin
      t = num / RW'(DEN);
      r = num % RW'(DEN);
      ramp_div = (num < 0 && r != 0) ? t - 1 : t;
    end
  endfunction

  // ---- state -----------------------------------------------------------------
  logic [SMPW-1:0] smp_cnt;
  logic            started;
  logic [JW-1:0]   j_cnt;
  logic [BLKW-1:0] play_blk;
  logic [JW-1:0]   tx_j;
  logic [SEQW-1:0] tx_blk;
  logic [DPW-1:0]  wr_ptr;

  logic signed [DW-1:0] dry_mem [0:DRY_L-1][0:N_CH-1];
  logic signed [DW-1:0] hold_q  [0:N_CH-1];

  logic [1:0]      st;
  logic [KW-1:0]   k;
  logic [31:0]     a_start;
  logic [31:0]     a_cur;

  // RX staging + committed slots
  logic signed [DW-1:0] stg_word [0:NW-1];
  logic                 stg_flag [0:NW-1];
  logic [RXW-1:0]       stg_wc;
  logic [SEQW-1:0]      stg_seq;
  logic signed [DW-1:0] rx_word  [0:RX_SLOTS-1][0:NW-1];
  logic                 rx_flag  [0:RX_SLOTS-1][0:NW-1];
  logic                 slot_valid [0:RX_SLOTS-1];
  logic [SEQW-1:0]      slot_seq   [0:RX_SLOTS-1];
  logic [SMPW-1:0]      slot_arr   [0:RX_SLOTS-1];

  // ---- handshakes -------------------------------------------------------------
  logic in_fire, out_fire, tx_fire, rx_fire;
  assign x_ready      = ((~y_valid) | y_ready) & ((~dma_tx_valid) | dma_tx_ready);
  assign in_fire      = x_valid & x_ready;
  assign out_fire     = y_valid & y_ready;
  assign tx_fire      = dma_tx_valid & dma_tx_ready;
  assign dma_rx_ready = ~rst;
  assign rx_fire      = dma_rx_valid & dma_rx_ready;

  assign wd_state = st;
  assign wd_a_q   = a_cur;

  // ---- input symmetric clamp --------------------------------------------------
  logic signed [DW-1:0] x_clamped [0:N_CH-1];
  always_comb begin
    for (int ss = 0; ss < N_CH; ss++) begin
      x_clamped[ss] = x_in[ss*DW +: DW];
      if (x_in[ss*DW +: DW] == 24'sh800000) x_clamped[ss] = 24'sh800001;
    end
  end

  // ---- RX word unpack + defensive symmetric clamp ------------------------------
  logic signed [DW-1:0] rx_raw, rx_cl;
  logic                 rx_fl;
  assign rx_raw = dma_rx_data[WW-1:WS];
  assign rx_cl  = (rx_raw == 24'sh800000) ? 24'sh800001 : rx_raw;
  assign rx_fl  = dma_rx_sat | (rx_raw == 24'sh800000);

  // ---- watchdog boundary decision ----------------------------------------------
  logic boundary;
  assign boundary = started & (j_cnt == {JW{1'b0}});

  logic [SW-1:0] rd_slot;
  assign rd_slot = play_blk[SW-1:0];

  logic blk_ok;
  assign blk_ok = slot_valid[rd_slot]
               && (slot_seq[rd_slot] == play_blk[SEQW-1:0])
               && (slot_arr[rd_slot] <  smp_cnt)
               && (slot_arr[rd_slot] >= smp_cnt - DEADLINE);

  logic [1:0]    st_b;
  logic [KW-1:0] k_b;
  logic [31:0]   as_b;
  logic          miss_evt, recov_evt;
  always_comb begin
    st_b = st; k_b = k; as_b = a_start; miss_evt = 1'b0; recov_evt = 1'b0;
    if (boundary) begin
      if (!blk_ok) begin
        miss_evt = 1'b1;
        if (st == WET) begin
          st_b = TO_DRY; k_b = {KW{1'b0}}; as_b = a_cur;
        end
      end else if (st == DRY) begin
        recov_evt = 1'b1;
        st_b = TO_WET; k_b = {KW{1'b0}}; as_b = a_cur;
      end
    end
  end

  // ---- fade-word ramp ----------------------------------------------------------
  logic [31:0] a_tgt;
  assign a_tgt = (st_b == TO_DRY) ? UNITY : 32'd0;

  logic signed [32:0] d33;
  ramp_t d_w, k_w, rnum, q_w;
  logic [31:0] a_ramp;
  always_comb begin
    d33    = {1'b0, a_tgt} - {1'b0, as_b};
    d_w    = {{(RW-33){d33[32]}}, d33};
    k_w    = {{(RW-KW){1'b0}}, k_b} + {{(RW-1){1'b0}}, 1'b1};
    rnum   = (d_w <<< 1) * k_w + R_W;
    q_w    = ramp_div(rnum);
    a_ramp = as_b + q_w[31:0];
  end

  logic [1:0]    st_n;
  logic [KW-1:0] k_n;
  logic [31:0]   a_n;
  always_comb begin
    st_n = st_b; k_n = k_b; a_n = a_cur;
    case (st_b)
      TO_DRY, TO_WET: begin
        if (k_b == K_END) begin
          a_n  = a_tgt;
          st_n = (st_b == TO_DRY) ? DRY : WET;
          k_n  = {KW{1'b0}};
        end else begin
          a_n = a_ramp;
          k_n = k_b + 1'b1;
        end
      end
      WET:     a_n = 32'd0;
      DRY:     a_n = UNITY;
      default: a_n = a_cur;
    endcase
  end

  // ---- wet/dry gather ----------------------------------------------------------
  logic live;
  assign live = started & ((st_n == WET) | (st_n == TO_WET));

  logic signed [DW-1:0] wet_sel [0:N_CH-1];
  logic                 wet_f   [0:N_CH-1];
  logic signed [DW-1:0] y_cl    [0:N_CH-1];
  logic                 sat_cl  [0:N_CH-1];

  // ---- per-channel complementary mix -------------------------------------------
  wide_t wv, dv, gwv, gdv, pw, pd, prw, prd, acc56, y_pre;
  logic signed [AW-1:0] acc48;
  logic [31:0] gw32;
  always_comb begin
    gw32 = UNITY - a_n;
    for (int cc = 0; cc < N_CH; cc++) begin
      if (live) begin
        wet_sel[cc] = rx_word[rd_slot][cc*B + 32'(j_cnt)];
        wet_f[cc]   = rx_flag[rd_slot][cc*B + 32'(j_cnt)];
      end else begin
        wet_sel[cc] = hold_q[cc];
        wet_f[cc]   = 1'b0;
      end
      wv  = {{(W-DW){wet_sel[cc][DW-1]}}, wet_sel[cc]};
      dv  = {{(W-DW){dry_mem[wr_ptr][cc][DW-1]}}, dry_mem[wr_ptr][cc]};
      gwv = {{(W-32){1'b0}}, gw32};
      gdv = {{(W-32){1'b0}}, a_n};
      pw  = wv * gwv;
      pd  = dv * gdv;
      prw = (pw + PHALF) >>> PROD_SHIFT;
      prd = (pd + PHALF) >>> PROD_SHIFT;
      acc56 = prw + prd;
      acc48 = acc56[AW-1:0];
      y_pre = ($signed({{(W-AW){acc48[AW-1]}}, acc48}) + OHALF) >>> OUT_SHIFT;
      y_cl[cc]   = (y_pre > DMAX_W) ? DMAX_W[DW-1:0] :
                   (y_pre < DMIN_W) ? DMIN_W[DW-1:0] : y_pre[DW-1:0];
      sat_cl[cc] = (y_pre > DMAX_W) || (y_pre < DMIN_W)
                   || (wet_f[cc] && (a_n != UNITY));
    end
  end

  // ---- RX commit window --------------------------------------------------------
  logic            hi_valid;
  logic [SEQW-1:0] b_lo, b_hi;
  logic            rx_commit_ok;
  assign hi_valid     = (smp_cnt >= B);
  assign b_lo         = started ? (play_blk[SEQW-1:0] + 1'b1) : {SEQW{1'b0}};
  assign b_hi         = tx_blk - 1'b1;
  assign rx_commit_ok = hi_valid && ((dma_rx_seq == b_lo) || (dma_rx_seq == b_hi));

  logic [SW-1:0] wr_slot;
  assign wr_slot = dma_rx_seq[SW-1:0];

  // ---- audio pipeline + watchdog + TX register ----------------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      y_out        <= '0;
      sat_flag     <= '0;
      y_valid      <= 1'b0;
      dma_tx_data  <= '0;
      dma_tx_smp   <= '0;
      dma_tx_blk   <= '0;
      dma_tx_last  <= 1'b0;
      dma_tx_valid <= 1'b0;
      smp_cnt      <= '0;
      started      <= 1'b0;
      j_cnt        <= '0;
      play_blk     <= '0;
      tx_j         <= '0;
      tx_blk       <= '0;
      wr_ptr       <= '0;
      st           <= WET;
      k            <= '0;
      a_start      <= '0;
      a_cur        <= '0;
      miss_pulse   <= 1'b0;
      recov_pulse  <= 1'b0;
      for (int cc = 0; cc < N_CH; cc++) hold_q[cc] <= '0;
      for (int dd = 0; dd < DRY_L; dd++)
        for (int cc = 0; cc < N_CH; cc++) dry_mem[dd][cc] <= '0;
    end else begin
      if (out_fire) begin
        y_valid     <= 1'b0;
        miss_pulse  <= 1'b0;
        recov_pulse <= 1'b0;
      end
      if (tx_fire) dma_tx_valid <= 1'b0;
      if (in_fire) begin
        for (int cc = 0; cc < N_CH; cc++) dry_mem[wr_ptr][cc] <= x_clamped[cc];
        wr_ptr <= (wr_ptr == D_LAST) ? {DPW{1'b0}} : wr_ptr + 1'b1;
        for (int cc = 0; cc < N_CH; cc++)
          dma_tx_data[cc*WW +: WW] <= {x_clamped[cc], {WS{1'b0}}};
        dma_tx_smp   <= tx_j;
        dma_tx_blk   <= tx_blk;
        dma_tx_last  <= (tx_j == J_LAST);
        dma_tx_valid <= 1'b1;
        tx_j <= (tx_j == J_LAST) ? {JW{1'b0}} : tx_j + 1'b1;
        if (tx_j == J_LAST) tx_blk <= tx_blk + 1'b1;
        for (int cc = 0; cc < N_CH; cc++) begin
          y_out[cc*DW +: DW] <= y_cl[cc];
          sat_flag[cc]       <= sat_cl[cc];
        end
        y_valid <= 1'b1;
        st          <= st_n;
        k           <= k_n;
        a_start     <= as_b;
        a_cur       <= a_n;
        miss_pulse  <= miss_evt;
        recov_pulse <= recov_evt;
        if (live)
          for (int cc = 0; cc < N_CH; cc++) hold_q[cc] <= wet_sel[cc];
        smp_cnt <= smp_cnt + 1'b1;
        if (smp_cnt == L - 1) started <= 1'b1;
        if (started) begin
          if (j_cnt == J_LAST) begin
            j_cnt    <= {JW{1'b0}};
            play_blk <= play_blk + 1'b1;
          end else begin
            j_cnt <= j_cnt + 1'b1;
          end
        end
      end
    end
  end

  // ---- RX staging + atomic block commit / late discard ---------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      stg_wc         <= '0;
      stg_seq        <= '0;
      dma_rx_discard <= 1'b0;
      for (int s = 0; s < RX_SLOTS; s++) begin
        slot_valid[s] <= 1'b0;
        slot_seq[s]   <= '0;
        slot_arr[s]   <= '0;
      end
    end else begin
      dma_rx_discard <= 1'b0;
      if (rx_fire) begin
        if (stg_wc != {RXW{1'b0}} && dma_rx_seq != stg_seq) begin
          // Report loss of the old partial block independently of the new
          // sequence's window. This beat starts the replacement block.
          dma_rx_discard <= 1'b1;
          stg_seq     <= dma_rx_seq;
          stg_word[0] <= rx_cl;
          stg_flag[0] <= rx_fl;
          stg_wc      <= {{(RXW-1){1'b0}}, 1'b1};
        end else begin
          if (stg_wc == {RXW{1'b0}}) stg_seq <= dma_rx_seq;
          stg_word[stg_wc] <= rx_cl;
          stg_flag[stg_wc] <= rx_fl;
          if (stg_wc == RX_LAST) begin
            stg_wc <= '0;
            if (rx_commit_ok) begin
              slot_valid[wr_slot] <= 1'b1;
              slot_seq[wr_slot]   <= dma_rx_seq;
              slot_arr[wr_slot]   <= smp_cnt;
              for (int w = 0; w < NW; w++) begin
                rx_word[wr_slot][w] <= (w == 32'(RX_LAST)) ? rx_cl : stg_word[w];
                rx_flag[wr_slot][w] <= (w == 32'(RX_LAST)) ? rx_fl : stg_flag[w];
              end
            end else begin
              dma_rx_discard <= 1'b1;
            end
          end else begin
            stg_wc <= stg_wc + 1'b1;
          end
        end
      end
    end
  end

`ifdef PCIE_INSERT_PROPERTIES
  // Observe internal nets directly. Native Yosys cannot elaborate bind.
  pcie_insert_props u_props (
    .y_ready(y_ready), .dma_tx_ready(dma_tx_ready),
    .clk(clk), .rst(rst),
    .in_fire(in_fire), .out_fire(out_fire), .tx_fire(tx_fire), .rx_fire(rx_fire),
    .smp_cnt(smp_cnt), .started(started), .j_cnt(j_cnt), .play_blk(play_blk),
    .tx_j(tx_j), .tx_blk(tx_blk), .wr_ptr(wr_ptr),
    .st(st), .k(k), .a_start(a_start), .a_cur(a_cur),
    .boundary(boundary), .blk_ok(blk_ok), .live(live),
    .rd_slot(rd_slot), .stg_wc(stg_wc), .stg_seq(stg_seq),
    .rx_commit_ok(rx_commit_ok), .dma_rx_seq(dma_rx_seq),
    .f_slot_valid({slot_valid[3], slot_valid[2], slot_valid[1], slot_valid[0]}),
    .f_slot_seq({slot_seq[3], slot_seq[2], slot_seq[1], slot_seq[0]}),
    .f_slot_arr({slot_arr[3], slot_arr[2], slot_arr[1], slot_arr[0]}),
    .f_dry_flat({dry_mem[19][0], dry_mem[18][0], dry_mem[17][0], dry_mem[16][0],
                 dry_mem[15][0], dry_mem[14][0], dry_mem[13][0], dry_mem[12][0],
                 dry_mem[11][0], dry_mem[10][0], dry_mem[9][0],  dry_mem[8][0],
                 dry_mem[7][0],  dry_mem[6][0],  dry_mem[5][0],  dry_mem[4][0],
                 dry_mem[3][0],  dry_mem[2][0],  dry_mem[1][0],  dry_mem[0][0]}),
    .hold0(hold_q[0]), .wet_sel0(wet_sel[0]), .x_cl0(x_clamped[0]),
    .y_out(y_out), .sat_flag0(sat_flag[0]), .y_valid(y_valid), .x_ready(x_ready),
    .dma_tx_data(dma_tx_data), .dma_tx_smp(dma_tx_smp), .dma_tx_blk(dma_tx_blk),
    .dma_tx_last(dma_tx_last), .dma_tx_valid(dma_tx_valid),
    .dma_rx_ready(dma_rx_ready), .dma_rx_discard(dma_rx_discard),
    .wd_state(wd_state), .wd_a_q(wd_a_q),
    .miss_pulse(miss_pulse), .recov_pulse(recov_pulse)
);
`endif
endmodule

`default_nettype wire
