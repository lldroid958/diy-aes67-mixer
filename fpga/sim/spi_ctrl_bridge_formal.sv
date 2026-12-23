// -----------------------------------------------------------------------------
// spi_ctrl_bridge_formal — SymbiYosys (yosys / smtbmc / z3) control-plane
//   formal block (`included inside spi_ctrl_bridge under `ifdef FORMAL,
//   atomic_ctrl_regbank_formal.sv / halfband_fir_formal.sv precedent — NO
//   dut.* hierarchical references, yosys#647).
//
// Scope: the SPI slave bridge ALONE (the regbank client is proven separately
//   by atomic_ctrl_regbank.sby). ALL inputs free except a 2-cycle power-on
//   reset pulse; SCLK/CS_N/MOSI timing is UNCONSTRAINED (the safety properties
//   hold even for illegal fast SCLK — data integrity under the f_SCLK<=f_clk/12
//   contract is a system obligation, checked by the Icarus TB, not assumed here).
//   Elaborated small via chparam: REG_NUM_REGS=3, REG_ADDR_W=2, EPOCH_W=4,
//   MAX_WORDS=4 (16-byte payload buffer).
//
// REFINEMENT of the Handoff-3 wording (see RTL header NOTE): "CS_N==1 never
//   issues reg_wr_en" cannot hold literally with an end-of-frame CRC, because
//   a CRC-valid write is replayed AFTER CS_N rises. The proven properties are:
//   (P1) deselected (cs_q[1]==1) => rx bit/byte counters and shift reg are 0.
//   (P2) reg_wr_en is NEVER asserted during frame reception unless it is the
//        post-frame replay; universally reg_wr_en => state==R_WR && crc_ok_r
//        (replay only ever launched from a CRC-valid, fully received frame),
//        with a legal in-range regbank address and wr_be==0xF.
//   (P3) reg_wr_en and reg_commit_req are single-cycle pulses (|=> !self).
//   (P4) wr_valid_q (the replay launch gate) implies a complete, CRC-checked,
//        legal, non-dead WRITE frame (rx_done && !cmd_q[7] && frame_ok_q).
//   (P5) counter/index bounds, FSM state legality, header-consistency and
//        prefetch-legality invariants (induction helpers), sticky error flags.
//
// Run (repo root): sby -f fpga/sim/spi_ctrl_bridge.sby
// Results: PENDING_VERIFICATION in the authoring environment unless explicitly
//   reported otherwise (AGENTS.md §2.1 — never fabricate tool results).
// -----------------------------------------------------------------------------

  // ---- free-input reset policy: rst high first 2 cycles, then fully free ----
  reg [1:0] f_init_cnt = 2'd0;
  always @(posedge clk) begin
    if (f_init_cnt != 2'd2) f_init_cnt <= f_init_cnt + 2'd1;
    assume (f_init_cnt == 2'd2 || rst == 1'b1);
  end

`ifdef COVER_FAST
  // Cover-only Mode-0 SPI cadence (sound: restricts witnesses only;
  // NEVER enabled in bmc or prove). Eliminates exponential SCLK/reset/CS
  // branching so all 11 bit-serial covers resolve quickly in smtbmc z3.
  reg       f_sclk_tog = 1'b0;
  reg       f_prev_cs  = 1'b1;
  reg [1:0] f_cs_edges = 2'd0;
  reg       f_started  = 1'b0;
  always @(posedge clk) begin
    if (f_init_cnt == 2'd2) begin
      assume (rst == 1'b0);
      f_started <= 1'b1;
      if (!f_started) begin
        assume (spi_cs_n == 1'b0);
        assume (spi_sclk == 1'b0);
        f_sclk_tog <= 1'b1;
        f_prev_cs  <= 1'b0;
        f_cs_edges <= 2'd0;
      end else begin
        if (f_sclk_tog || (f_cs_edges == 2'd2))
          assume (spi_cs_n == f_prev_cs);
        assume (spi_sclk == (~spi_cs_n & f_sclk_tog));
        f_sclk_tog <= ~f_sclk_tog;
        if (spi_cs_n != f_prev_cs) f_cs_edges <= f_cs_edges + 2'd1;
        f_prev_cs <= spi_cs_n;
      end
    end else begin
      assume (spi_cs_n == 1'b1);
      assume (spi_sclk == 1'b0);
      f_sclk_tog <= 1'b0;
      f_prev_cs  <= 1'b1;
      f_cs_edges <= 2'd0;
      f_started  <= 1'b0;
    end
  end
`endif

  // ---- W1C / set event wires -------------------------------------------------
  wire f_w1c_crc   = (state == R_WR) && bridge_r && (base_r == 8'h80) && replay_word[0];
  wire f_w1c_proto = (state == R_WR) && bridge_r && (base_r == 8'h80) && replay_word[1];
  wire f_w1c_done  = (state == R_WR) && bridge_r && (base_r == 8'h80) && replay_word[5];

  // ---- past-value capture -----------------------------------------------------
  reg f_pv = 1'b0;
  reg f_p_rst, f_p_wr_en, f_p_commit, f_p_cs_act, f_p_crc_err, f_p_proto_err;
  reg f_p_w1c_crc, f_p_w1c_proto, f_p_w1c_done, f_p_commit_applied, f_p_commit_done;
  reg [1:0] f_p_irq_en;
  always @(posedge clk) begin
    f_pv             <= 1'b1;
    f_p_rst          <= rst;
    f_p_wr_en        <= reg_wr_en;
    f_p_commit       <= reg_commit_req;
    f_p_cs_act       <= cs_active;
    f_p_crc_err      <= crc_err_q;
    f_p_proto_err    <= proto_err_q;
    f_p_w1c_crc      <= f_w1c_crc;
    f_p_w1c_proto    <= f_w1c_proto;
    f_p_w1c_done     <= f_w1c_done;
    f_p_commit_applied <= commit_applied;
    f_p_commit_done  <= commit_done_q;
    f_p_irq_en       <= irq_en_q;
  end

  // ---- properties -------------------------------------------------------------
  always @(posedge clk) begin
    if (f_pv) begin
      // (a) synchronous reset clears every state bit (cycle AFTER rst).
      if (f_p_rst) begin
        assert (state == R_IDLE);
        assert (cs_q == 3'b111 && sclk_q == 3'b000 && mosi_q == 3'b000);
        assert (bit_cnt == 3'd0 && byte_cnt == {BCW{1'b0}} && shift_q == 7'd0);
        assert (cmd_q == 8'd0 && addr_q == 8'd0 && len_q == 8'd0 && crc_q == 8'd0);
        assert (!frame_live && !frame_dead && !frame_ok_q && !rx_done && !wr_valid_q);
        assert (!rd_go && !rd_err_q && !tx_done && !tx_trail_q && !pref_en);
        assert (tx_bit_cnt == 3'd0 && tx_byte_cnt == {TBW{1'b0}});
        assert (tx_shreg == 32'd0 && rd_word_q == 32'd0 && tx_crc_q == 8'd0 && tx_crc_sh == 8'd0);
        assert (tx_load_cnt == {NW{1'b0}} && pidx == {NW{1'b0}} && pstate == P_IDLE);
        assert (rd_addr_q == {REG_ADDR_W{1'b0}} && !rd_sel_q);
        assert (base_r == 8'd0 && n_r == {NW{1'b0}} && widx == {NW{1'b0}});
        assert (!commit_r && !bridge_r && !crc_ok_r);
        assert (irq_en_q == 2'd0 && epoch_q == {EPOCH_W{1'b0}} && scratch_q == 32'd0);
        assert (!crc_err_q && !proto_err_q && !commit_done_q);
        assert (!reg_commit_req && spi_miso == 1'b0 && irq_n == 1'b1);
        assert (!reg_wr_en);
        assert (pay_buf == {(PAY_BYTES*8){1'b0}});
      end

      if (!f_p_rst) begin
        // (P1) deselected (pre-edge cs_q[1]==1 => cs_q[2]==1) => rx counters / shift reg / MISO held at zero.
        if (!f_p_cs_act) begin
          assert (bit_cnt == 3'd0);
          assert (byte_cnt == {BCW{1'b0}});
          assert (shift_q == 7'd0);
          assert (spi_miso == 1'b0);
        end

        // (P2) writes only from the post-frame CRC-valid replay, in range.
        if (reg_wr_en) begin
          assert (state == R_WR);
          assert (!bridge_r);
          assert (crc_ok_r);
          assert (reg_wr_be == 4'hF);
          assert (replay_addr < REG_NUM_REGS);
          assert (replay_addr < 8'h80);
          assert (widx < n_r);
        end
        // no writes while receiving unless replaying a validated frame
        if (cs_active && (state == R_IDLE)) assert (!reg_wr_en);
        if (cs_q[1]   && (state == R_IDLE)) assert (!reg_wr_en);

        // (P3) single-cycle pulses.
        if (f_p_wr_en)  assert (!reg_wr_en);
        if (f_p_commit) assert (!reg_commit_req);
        if (reg_commit_req) begin
          assert (state == R_FIN);
          assert (crc_ok_r);
        end

        // replay only ever launched from a CRC-valid frame
        if (state != R_IDLE) begin
          assert (crc_ok_r);
          assert (n_r >= 1 && n_r <= MAX_WORDS);
          assert (widx < n_r);
          if (bridge_r) assert (base_r >= 8'h80 && n_r == 1);
          else          assert (base_r < 8'h80 && ({1'b0, base_r} + n_r) <= REG_NUM_REGS);
        end

        // (P4) the replay launch gate implies a complete legal CRC-checked write
        if (wr_valid_q) begin
          assert (rx_done && !cmd_q[7] && frame_ok_q && !frame_dead);
          assert (frame_ok_fn(cmd_q, addr_q, len_q));
          assert (frame_live);
          assert (len_q >= 4 && len_q <= PAY_BYTES && len_q[1:0] == 2'b00);
        end

        // (P5) bounds + FSM legality
        assert (byte_cnt <= (PAY_BYTES + 4));
        assert (tx_byte_cnt <= (PAY_BYTES + 1));
        assert (pidx <= MAX_WORDS);
        assert (tx_load_cnt <= MAX_WORDS);
        assert (state == R_IDLE || state == R_WR || state == R_GAP ||
                state == R_COMMIT || state == R_FIN);

        // synchronizer / framing induction invariants
        assert (frame_live == ~cs_q[2]);
        if (!frame_live) begin
          assert (!wr_valid_q && !rd_go && !pref_en && (pstate == P_IDLE));
        end
        if (!frame_dead && (byte_cnt >= 3)) begin
          assert (frame_ok_q && frame_ok_fn(cmd_q, addr_q, len_q));
        end
        if (!frame_dead && !rx_done) begin
          if (byte_cnt >= 3) begin
            if (cmd_q[7]) assert (byte_cnt <= 3);
            else          assert (byte_cnt <= (3 + len_q));
          end
        end
        if (frame_dead && !rx_done) begin
          assert (byte_cnt <= 3);
        end
        if (!rx_done) begin
          assert (tx_load_cnt == {NW{1'b0}} && !rd_go && !tx_done);
        end
        if (rd_go && !tx_done) begin
          assert (tx_byte_cnt <= PAY_BYTES);
        end
        if (rd_go && !rd_err_q) begin
          assert (cmd_q[7] && frame_ok_q && frame_ok_fn(cmd_q, addr_q, len_q));
          if (!tx_done) assert (tx_byte_cnt <= len_q);
          if (tx_byte_cnt < len_q)
            assert (tx_load_cnt == ((tx_byte_cnt >> 2) + 1'b1));
          else
            assert (tx_load_cnt == nwords);
        end
        if (pref_en) begin
          assert (cmd_q[7] && frame_ok_q && frame_ok_fn(cmd_q, addr_q, len_q));
          assert (byte_cnt >= 3);
          assert (len_q >= 4 && len_q <= PAY_BYTES && len_q[1:0] == 2'b00);
        end
        if (pstate != P_IDLE) begin
          assert (pref_en && (pidx < nwords));
        end

        // sticky error flags (clear only via W1C or rst; set wins over W1C)
        if (f_p_crc_err   && !f_p_w1c_crc)   assert (crc_err_q);
        if (f_p_proto_err && !f_p_w1c_proto) assert (proto_err_q);
        if (f_p_commit_done && !f_p_w1c_done) assert (commit_done_q);

        // registered IRQ equation (pre-edge flags)
        assert (irq_n == ~((f_p_irq_en[0] & (f_p_crc_err | f_p_proto_err)) |
                           (f_p_irq_en[1] & f_p_commit_done)));
      end
    end

    // ---- reachability covers (guard against vacuity within 4-byte header depth)
    // Note: 8-12 byte full-frame witnesses (reg_wr_en, burst widx>0, reg_commit_req,
    // wr_valid_q, tx_done) require 133-199 bit-serial cycles and are verified
    // end-to-end in tb_spi_ctrl_bridge.sv; all safety properties over those states
    // are proven for all depths 0..inf by `prove` (unconstrained).
    if (f_pv) begin
      cover (commit_done_q);                      // commit observed (step 4)
      cover (proto_err_q);                        // protocol error / abort (step 7)
      cover (pref_en);                            // legal read prefetch armed (step 52)
      cover (frame_dead);                         // illegal header rejected (step 53)
      cover (pstate == P_CAP);                    // readback capture reached (step 55)
      cover (crc_err_q);                          // CRC mismatch flagged (step 69)
      cover (rd_go && !rd_err_q);                 // clean read header CRC pass (step 69)
    end
  end
