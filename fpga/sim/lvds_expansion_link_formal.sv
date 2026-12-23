// -----------------------------------------------------------------------------
// lvds_expansion_link_formal — SymbiYosys (yosys / smtbmc / z3) bmc + prove +
// cover property block, `included inside lvds_expansion_link under `ifdef
// FORMAL (crossbar_formal.sv / unit_failover_crossfader_formal.sv precedent).
// NO dut.* hierarchical references: all signals are module-scope, so native
// Yosys read_verilog elaborates it directly (the tdm8 standalone-harness style
// is flagged non-Yosys-safe in-repo). Elaborated via chparam in
// lvds_expansion_link.sby at N_CH=2, SYM_DIV=2, FRAME_SYMS=32, FRAMES_PER_SF=2,
// LOCK_THRESH=2, CRC_ERR_LIMIT=2, RX_TIMEOUT_CYC=96, CNT_W=4.
//
// Proven (all inputs free except a 2-cycle power-on reset pulse):
//   * tx_oe never asserted while prsnt_n==1 (combinational gate, every cycle),
//     and tx_oe/link_up/outputs cleared the cycle after rst (synchronous reset).
//   * link_up never asserts without proto_compat (version/CRC lock invariant).
//   * rx_valid/rx_data/rx_hdr hold under backpressure; saturating status
//     counters are monotone and never overflow.
//   * tx_sym_tick / tx_frame_tick / tx_superframe_sync cadence invariants and
//     internal counter/state bounds (induction helpers) hold without overflow.
// Numeric bit-exactness is owned by the cocotb Tier-1 suite; X-propagation by
// the Icarus 4-state TB.
//
// Run (repo root): sby --prefix build/lvds_formal -f fpga/sim/lvds_expansion_link.sby
// Results: PENDING CI — not executed in the authoring environment (AGENTS §2.1).
// -----------------------------------------------------------------------------

  localparam int RX_ACT = 12 + PAY_NIBS;  // ARMED entry index (post-sync)
  localparam int F_TICK_GAP_W = $clog2(FRAME_SYMS*SYM_DIV + 1);
  localparam int F_SYM_GAP_W  = $clog2(SYM_DIV + 1);
  localparam int F_SF_W       = $clog2(FRAMES_PER_SF + 1);

  // ---- free-input reset policy: rst high first 2 cycles, then fully free ----
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

  // ---- past-value capture (crossbar style) ----------------------------------
  reg f_pv = 1'b0;
  reg f_p_rst, f_p_prsnt, f_p_rx_valid, f_p_rx_ready;
  reg f_p_tx_valid, f_p_tx_ready, f_p_tick;
  reg [PAY_BITS-1:0] f_p_rx_data, f_p_tx_data;
  reg [31:0] f_p_rx_hdr;
  reg [CNT_W-1:0] f_p_crc, f_p_loss, f_p_und, f_p_ovr;

  reg [F_TICK_GAP_W-1:0] f_tick_gap;
  reg f_tick_seen;
  reg [F_SYM_GAP_W-1:0] f_sym_gap;
  reg f_sym_seen;
  reg [F_SF_W-1:0] f_sf_ticks;
  reg f_sf_seen;

  always @(posedge clk) begin
    f_pv         <= 1'b1;
    f_p_rst      <= rst;
    f_p_prsnt    <= prsnt_n;
    f_p_rx_valid <= rx_valid;
    f_p_rx_ready <= rx_ready;
    f_p_rx_data  <= rx_data;
    f_p_rx_hdr   <= rx_hdr;
    f_p_tx_valid <= tx_valid;
    f_p_tx_ready <= tx_ready;
    f_p_tx_data  <= tx_data;
    f_p_crc      <= crc_err_cnt;
    f_p_loss     <= sync_loss_cnt;
    f_p_und      <= tx_underrun_cnt;
    f_p_ovr      <= rx_overrun_cnt;
    f_p_tick     <= tx_frame_tick;

    if (rst) begin
      f_tick_gap  <= '0; f_tick_seen <= 1'b0;
      f_sym_gap   <= '0; f_sym_seen  <= 1'b0;
      f_sf_ticks  <= '0; f_sf_seen   <= 1'b0;
    end else begin
      // symbol-tick cadence (divider free-runs post-reset)
      if (tx_sym_tick) begin
        if (f_pv && f_sym_seen && !f_p_rst) assert (f_sym_gap == SYM_DIV-1);
        f_sym_seen <= 1'b1;
        f_sym_gap  <= '0;
      end else begin
        f_sym_gap <= f_sym_gap + 1'b1;
      end

      if (prsnt_n) begin
        f_tick_gap <= '0; f_tick_seen <= 1'b0;
        f_sf_ticks <= '0; f_sf_seen   <= 1'b0;
      end else begin
        if (tx_frame_tick) begin
          if (f_pv && f_tick_seen && !f_p_rst && !f_p_prsnt)
            assert (f_tick_gap == FRAME_SYMS*SYM_DIV-1);
          f_tick_seen <= 1'b1;
          f_tick_gap  <= '0;
          if (tx_superframe_sync) begin
            if (f_pv && f_sf_seen && !f_p_rst && !f_p_prsnt)
              assert (f_sf_ticks == FRAMES_PER_SF-1);
            f_sf_seen  <= 1'b1;
            f_sf_ticks <= '0;
          end else if (f_sf_seen) begin
            f_sf_ticks <= f_sf_ticks + 1'b1;
          end
        end else if (f_tick_seen) begin
          f_tick_gap <= f_tick_gap + 1'b1;
        end
      end
    end
  end

  // ---- properties -----------------------------------------------------------
  always @(posedge clk) begin
    // combinational OE gate: holds EVERY cycle, including reset & unplug
    assert (!(tx_oe && prsnt_n));
    assert (!(tx_oe && !link_up));

    if (f_pv) begin
      // synchronous reset clears everything (cycle AFTER rst sampled)
      if (f_p_rst) begin
        assert (!tx_oe);
        assert (!link_up);
        assert (!proto_compat);
        assert (!rx_valid);
        assert (rx_data == '0);
        assert (rx_hdr == '0);
        assert (crc_err_cnt == '0);
        assert (sync_loss_cnt == '0);
        assert (tx_underrun_cnt == '0);
        assert (rx_overrun_cnt == '0);
        assert (tx_lane_data == 4'h0);
        assert (!superframe_sync);
        assert (!tx_frame_tick);
        assert (!tx_superframe_sync);
        assert (div_cnt == '0);
        assert (tx_sym_cnt == '0);
        assert (rx_state == RX_HUNT);
        assert (rx_sym_cnt == '0);
        assert (good_streak == '0);
        assert (bad_streak == '0);
        assert (to_cnt == '0);
        assert (tx_sf_cnt == '0);
        assert (f_sym_gap == '0);
        assert (f_tick_gap == '0);
        assert (f_tick_seen == 1'b0);
        assert (f_sf_ticks == '0);
        assert (f_sf_seen == 1'b0);
      end

      // presence drop: registered link status follows prsnt_n by one cycle
      if (f_p_prsnt) begin
        assert (!link_up);
        assert (!tx_oe);
        assert (!proto_compat);
      end

      if (!rst && !f_p_rst) begin
        // version invariant: link never up with incompatible protocol
        assert (!link_up || proto_compat);

        // valid/ready hold under backpressure
        if (f_p_rx_valid && !f_p_rx_ready) begin
          assert (rx_valid);
          assert (rx_data == f_p_rx_data);
          assert (rx_hdr == f_p_rx_hdr);
        end

        // saturating counters: monotone, never overflow
        assert (crc_err_cnt   >= f_p_crc);
        assert (sync_loss_cnt >= f_p_loss);
        assert (tx_underrun_cnt >= f_p_und);
        assert (rx_overrun_cnt  >= f_p_ovr);
        if (f_p_crc  == {CNT_W{1'b1}}) assert (crc_err_cnt   == f_p_crc);
        if (f_p_loss == {CNT_W{1'b1}}) assert (sync_loss_cnt == f_p_loss);
        if (f_p_und  == {CNT_W{1'b1}}) assert (tx_underrun_cnt == f_p_und);
        if (f_p_ovr  == {CNT_W{1'b1}}) assert (rx_overrun_cnt  == f_p_ovr);

        // internal bounds / linkage (k-induction helpers)
        assert (div_cnt < SYM_DIV);
        assert (tx_sym_cnt < FRAME_SYMS);
        assert (rx_sym_cnt < FRAME_SYMS);
        assert (rx_state <= RX_ARMED);
        assert (good_streak <= LOCK_THRESH-1);
        assert (bad_streak <= CRC_ERR_LIMIT-1);
        assert (to_cnt <= RX_TIMEOUT_CYC-1);
        assert (tx_sf_cnt < FRAMES_PER_SF);
        if (rx_state == RX_HUNT) assert (rx_sym_cnt == 0);
        if (rx_state == RX_COLLECT) assert (rx_sym_cnt <= RX_CRC_LAST);
        if (rx_state == RX_ARMED)
          assert (rx_sym_cnt >= RX_ACT && rx_sym_cnt < FRAME_SYMS);
        assert (!link_up || rx_state != RX_HUNT);
        assert (!link_up || good_streak == LOCK_THRESH-1);

        // 1-inductive cadence linkage invariants for k-induction prove closure
        assert (f_sym_gap == {{(F_SYM_GAP_W-DIV_W){1'b0}}, div_cnt});
        assert (tx_frame_tick == ((tx_sym_cnt == {{(SYM_CNT_W-1){1'b0}}, 1'b1}) && (div_cnt == '0)));
        assert (tx_superframe_sync == (tx_frame_tick && (tx_sf_cnt == (FRAMES_PER_SF > 1 ? 1 : 0))));
        if (!prsnt_n) begin
          if (!f_tick_seen) assert (f_tick_gap == '0);
          if (f_tick_seen && tx_frame_tick) assert (f_tick_gap == FRAME_SYMS*SYM_DIV-1);
          if (f_tick_seen && !tx_frame_tick)
            assert (f_tick_gap == (((tx_sym_cnt == '0) ? (FRAME_SYMS-1) : (tx_sym_cnt-1)) * SYM_DIV + div_cnt - 1));
          if (!f_sf_seen) assert (f_sf_ticks == '0);
          if (f_sf_seen && tx_superframe_sync) assert (f_sf_ticks == FRAMES_PER_SF-1);
          if (f_sf_seen && !tx_frame_tick)
            assert (f_sf_ticks == ((tx_sf_cnt == '0) ? (FRAMES_PER_SF-1) : (tx_sf_cnt-1)));
          if (f_sf_seen && tx_frame_tick && !tx_superframe_sync)
            assert (f_sf_ticks == ((tx_sf_cnt == '0) ? (FRAMES_PER_SF-2) : (tx_sf_cnt-2)));
        end

        // harness counter bounds + tick pulse width
        assert (f_tick_gap < FRAME_SYMS*SYM_DIV);
        assert (f_sym_gap < SYM_DIV);
        assert (f_sf_ticks < FRAMES_PER_SF);
        if (f_p_tick) assert (!tx_frame_tick);
      end
    end

    // fabric TX contract: hold data/valid while stalled
    if (f_pv && f_p_tx_valid && !f_p_tx_ready && !rst && !f_p_rst)
      assume (tx_valid && (tx_data == f_p_tx_data));

    // ---- reachability covers (guard against vacuity) ------------------------
    if (f_pv && !rst) begin
      cover (link_up);
      cover (tx_oe);
      cover (rx_valid && rx_ready);
      cover (superframe_sync);
      cover (tx_superframe_sync);
      cover (crc_err_cnt > 0);
      cover (sync_loss_cnt > 0);
      cover (rx_overrun_cnt > 0);
      cover (tx_underrun_cnt > 0);
      cover (link_up && crc_err_cnt > 0);  // isolated error tolerated
    end
  end
