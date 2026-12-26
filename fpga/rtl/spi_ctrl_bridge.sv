// -----------------------------------------------------------------------------
// spi_ctrl_bridge — CH32H417 SPI2 -> atomic_ctrl_regbank control-plane bridge.
//
// Gap      : Qwen Handoff 3 — SPI2 slave bridge for the GAP-17 atomic shadow
//            register bank (PR #48). params/fpga_and_latency.yaml
//            bank35_budget.ch32_spi2_irq_pins = 5 (SCLK/MOSI/MISO/CS_N/IRQ,
//            Bank 35, 3.3 V). Standards: docs/13-fpga-dsp-rtl-acceptance-
//            standards.md (control-plane formal, 4-state Icarus reset test).
//
// SPI mode 0 (CPOL=0, CPHA=0), slave. All pins cross into clk via 3-FF
//   synchronizers; edges are detected on stages 2/3. TIMING CONTRACT (master
//   obligation, NOT enforced in RTL): SCLK half-period >= 6 clk cycles
//   (f_SCLK <= f_clk/12; 100 MHz clk -> <= 8.33 MHz; recommend <= 4 MHz) and
//   CS_N rise >= 6 clk after the final SCLK rising edge. MISO is re-driven on
//   detected falling edges (3 clk sync + 1 output reg after the pin edge), so
//   the master samples a stable bit on the next rising edge.
//
// Frame protocol (MSB first, one CS_N-low window per frame):
//   WRITE: [CMD][ADDR][LEN][D0.31:24 .. D0.7:0]...[Dn-1][CRC8]
//          CRC8 covers CMD..last payload byte. Payload is buffered; NOTHING
//          is written during reception. At CS_N rise, iff the CRC matched
//          and the header was legal, the buffered words are replayed to the
//          regbank shadow port (one 1-cycle reg_wr_en pulse per word, >= 1
//          idle cycle between pulses), then an optional 1-cycle
//          reg_commit_req strobe (CMD[5]) arms the atomic audio_tick commit.
//   READ : [CMD][ADDR][LEN][CRC8hdr] then LEN+1 dummy bytes clocked by the
//          master. MISO = 0x00 during the 4 header bytes, then LEN data bytes
//          (active or shadow bank, MSB-first per word), then CRC8 over the
//          data bytes ONLY. On header-CRC/proto error the slave drives 0xFF
//          on EVERY post-header byte: CRC8(0xFF*n) != 0xFF for all n in
//          {4,8,..,64} (exhaustively checked), so the host CRC always fails
//          => guaranteed error detection even if LEN was corrupted on wire.
//
//   CMD bits: [7]=READ, [6]=BURST (auto-increment, LEN=4*n, n<=MAX_WORDS;
//             BURST=0 requires LEN=4), [5]=COMMIT_REQ (write only),
//             [4]=RD_SEL_SHADOW (regbank read only), [3:0]=0 (reserved).
//   ADDR: 0x00..REG_NUM_REGS-1 -> atomic_ctrl_regbank word address.
//         0x80..0xFF -> bridge-local registers (single word only, no commit):
//           0x80 STATUS  RO: [0]crc_err(sticky,W1C) [1]proto_err(sticky,W1C)
//                        [2]busy(replay active) [3]commit_pending
//                        [4]shadow_dirty [5]commit_done(sticky,W1C)
//                        [23:8]drop_conflict_cnt, rest 0. W1C via write.
//           0x81 IRQ_EN  RW [0]=err irq, [1]=commit_done irq (rest ignored)
//           0x82 EPOCH   RW [EPOCH_W-1:0] next commit epoch (auto-increments
//                        AFTER each issued commit strobe; regbank samples it
//                        at the arm edge, contract R5)
//           0x83 SCRATCH RW 32-bit loopback
//           0x84 ACTIVE_EPOCH RO (zero-extended)
//           0x85 COMMIT  WO: any write strobes reg_commit_req (epoch as 0x82)
//           0x86..0xFF   RO: external telemetry (ext_rd_addr/ext_rd_data);
//                            writes are no-ops (ECO-006).
//   LEN: payload bytes, 4..4*MAX_WORDS, multiple of 4. Regbank-space frames
//        must satisfy ADDR+LEN/4 <= REG_NUM_REGS (no silent address aliasing).
//
// Error semantics (sticky until W1C via STATUS or rst):
//   crc_err  : CRC mismatch (write frame or read header). Write dropped: no
//              shadow/active mutation ever (replay only starts from a
//              CRC-valid, fully received frame).
//   proto_err: illegal header, mid-frame CS_N abort, extra clocks after the
//              frame, or CS_N fall while a replay is still active (host must
//              poll STATUS.busy==0 before the next frame; replay <= 2*n+2
//              clk = 34 clk @ MAX_WORDS=16, ~0.34 us @ 100 MHz).
//   irq_n    : registered, active-low:
//              ~((IRQ_EN[0]&(crc_err|proto_err)) | (IRQ_EN[1]&commit_done)).
//
// Reset: synchronous active-high rst (atomic_ctrl_regbank convention); every
//   flop including the payload buffer is cleared => X-free after deassert
//   even with X inputs during rst. No vendor primitives, no latches, no
//   initial blocks, no delays. Vendor-neutral -g2012 / Verilator / Yosys.
//   Requires 2 <= EPOCH_W <= 32, 3 <= MAX_WORDS <= 64.
//
// NOTE on the Handoff-3 formal wording: "CS_N==1 never issues reg_wr_en" is
//   UNSATISFIABLE together with "CRC mismatch never mutates shadow" for an
//   end-of-frame CRC: valid writes can only be issued AFTER the frame (CS_N
//   high). The proven refinement (spi_ctrl_bridge_formal.sv) is: counters
//   held at 0 while deselected; reg_wr_en NEVER during reception (CS_N low);
//   while deselected, reg_wr_en only from the post-frame CRC-valid replay.
// -----------------------------------------------------------------------------
`default_nettype none

module spi_ctrl_bridge #(
    parameter int unsigned REG_NUM_REGS = 32,   // must match atomic_ctrl_regbank
    parameter int unsigned REG_ADDR_W   = 5,    // $clog2(REG_NUM_REGS)
    parameter int unsigned EPOCH_W      = 16,
    parameter int unsigned MAX_WORDS    = 16    // payload buffer = 4*MAX_WORDS bytes
) (
    input  wire  logic clk,
    input  wire  logic rst,                      // synchronous, active-high

    // SPI2 mode-0 slave pins (Bank 35)
    input  wire  logic spi_sclk,
    input  wire  logic spi_cs_n,
    input  wire  logic spi_mosi,
    output logic       spi_miso,
    output logic       irq_n,                    // active-low, registered

    // atomic_ctrl_regbank shadow-write client
    output logic                  reg_wr_en,     // 1-cycle pulse per valid word
    output logic [REG_ADDR_W-1:0] reg_wr_addr,
    output logic [31:0]           reg_wr_data,
    output logic [3:0]            reg_wr_be,
    output logic                  reg_commit_req,   // 1-cycle strobe
    output logic [EPOCH_W-1:0]    reg_commit_epoch,
    output logic [REG_ADDR_W-1:0] reg_rd_addr,
    output logic                  reg_rd_sel_shadow,
    input  wire  logic [31:0]     reg_rd_data,      // registered, latency 1

    // regbank status observability (same clk domain)
    input  wire  logic            commit_pending,
    input  wire  logic            commit_applied,
    input  wire  logic            shadow_dirty,
    input  wire  logic [15:0]     drop_conflict_cnt,
    input  wire  logic [EPOCH_W-1:0] active_epoch,

    // external read-only telemetry window (bridge space 0x86..0xFF, ECO-006)
    output wire  logic [7:0]         ext_rd_addr,
    input  wire  logic [31:0]        ext_rd_data
);

  localparam int unsigned PAY_BYTES = MAX_WORDS * 4;
  localparam int unsigned BCW = $clog2(PAY_BYTES + 8);   // rx byte counter width
  localparam int unsigned NW  = $clog2(MAX_WORDS + 1);   // word counter width
  localparam int unsigned TBW = $clog2(PAY_BYTES + 2);   // tx byte counter width

  // ---- replay FSM states -----------------------------------------------------
  localparam logic [2:0] R_IDLE = 3'd0, R_WR = 3'd1, R_GAP = 3'd2,
                         R_COMMIT = 3'd3, R_FIN = 3'd4;
  // ---- read prefetch FSM states ----------------------------------------------
  localparam logic [1:0] P_IDLE = 2'd0, P_ADDR = 2'd1, P_WAIT = 2'd2, P_CAP = 2'd3;

  // ---- 3-FF synchronizers (stage [1] is the settled level used for gating) ---
  logic [2:0] sclk_q, cs_q, mosi_q;
  wire logic sclk_rise =  sclk_q[1] & ~sclk_q[2];
  wire logic sclk_fall = ~sclk_q[1] &  sclk_q[2];
  wire logic cs_fall   = ~cs_q[1]   &  cs_q[2];    // selected
  wire logic cs_rise   =  cs_q[1]   & ~cs_q[2];    // deselected
  wire logic cs_active = ~cs_q[1];

  // ---- CRC-8: poly 0x07, init 0x00, no reflect, xorout 0x00 ("CRC-8") --------
  function automatic logic [7:0] crc8_byte(input logic [7:0] c,
                                           input logic [7:0] d);
    logic [7:0] r;
    begin
      r = c ^ d;
      for (int i = 0; i < 8; i++)
        r = r[7] ? ({r[6:0], 1'b0} ^ 8'h07) : {r[6:0], 1'b0};
      crc8_byte = r;
    end
  endfunction

  function automatic logic [7:0] crc8_word(input logic [7:0] c,
                                           input logic [31:0] w);
    begin
      crc8_word = crc8_byte(crc8_byte(crc8_byte(crc8_byte(c, w[31:24]),
                                              w[23:16]), w[15:8]), w[7:0]);
    end
  endfunction

  // ---- header legality (evaluated when LEN arrives) ---------------------------
  function automatic logic frame_ok_fn(input logic [7:0] cmd,
                                       input logic [7:0] addr,
                                       input logic [7:0] len);
    logic [8:0] endaddr;
    begin
      endaddr = {1'b0, addr} + {3'b0, len[7:2]};
      frame_ok_fn =
        (cmd[3:0] == 4'h0) &&
        (len != 8'd0) && (32'(len) <= PAY_BYTES) && (len[1:0] == 2'b00) &&
        (cmd[6] || (len == 8'd4)) &&                 // BURST=0 -> single word
        (!cmd[5] || !cmd[7]) &&                      // commit: writes only
        (!cmd[4] || (cmd[7] && (addr < 8'h80))) &&   // shadow sel: reg reads only
        ((addr < 8'h80) ? (32'(endaddr) <= REG_NUM_REGS)
                        : (!cmd[6] && !cmd[5]));     // bridge space: single, no commit
    end
  endfunction

  // ---- RX state ---------------------------------------------------------------
  logic [2:0]     bit_cnt;
  logic [BCW-1:0] byte_cnt;
  logic [6:0]     shift_q;
  logic [7:0]     cmd_q, addr_q, len_q, crc_q;
  logic           frame_live, frame_dead, frame_ok_q, rx_done, wr_valid_q;
  logic [PAY_BYTES*8-1:0] pay_buf;

  wire logic [7:0] rx_byte = {shift_q, mosi_q[2]};
  wire logic       is_crc_byte = (cmd_q[7] && (byte_cnt == 3)) ||
                                 (!cmd_q[7] && (32'(byte_cnt) == (3 + 32'(len_q))));
  wire logic [NW-1:0] nwords = len_q[NW+1:2];        // LEN/4 (LEN validated <= 4*MAX_WORDS)

  // ---- read TX / prefetch state ------------------------------------------------
  logic            rd_go, rd_err_q, tx_done, tx_trail_q, pref_en;
  logic [2:0]      tx_bit_cnt;
  logic [TBW-1:0]  tx_byte_cnt;
  logic [31:0]     tx_shreg, rd_word_q;
  logic [7:0]      tx_crc_q, tx_crc_sh;
  logic [NW-1:0]   tx_load_cnt, pidx;
  logic [1:0]      pstate;
  logic [REG_ADDR_W-1:0] rd_addr_q;
  logic                  rd_sel_q;
  wire logic [7:0] pref_addr = addr_q + {{(8-NW){1'b0}}, pidx};

  // ---- replay state -------------------------------------------------------------
  logic [2:0]      state;
  logic [7:0]      base_r;
  logic [NW-1:0]   n_r, widx;
  logic            commit_r, bridge_r, crc_ok_r;

  wire logic [7:0]    replay_addr = base_r + {{(8-NW){1'b0}}, widx};
  wire logic [NW+1:0] replay_idx  = {widx, 2'b00};
  wire logic [31:0]   replay_word = {
    pay_buf[(replay_idx    )*8 +: 8],
    pay_buf[(replay_idx + 1)*8 +: 8],
    pay_buf[(replay_idx + 2)*8 +: 8],
    pay_buf[(replay_idx + 3)*8 +: 8]
  };
  wire logic          replay_start = cs_rise & frame_live & wr_valid_q &
                                     ~frame_dead & ~cmd_q[7] & (state == R_IDLE);

  // ---- bridge-local registers -----------------------------------------------------
  logic [1:0]         irq_en_q;
  logic [EPOCH_W-1:0] epoch_q;
  logic [31:0]        scratch_q;
  logic               crc_err_q, proto_err_q, commit_done_q;
  logic [31:0]        epoch_ext, aepoch_ext, bridge_rd;

  wire logic busy = (state != R_IDLE);
  wire logic [31:0] status_word = {8'h00, drop_conflict_cnt, 2'b00,
                                   commit_done_q, shadow_dirty, commit_pending,
                                   busy, proto_err_q, crc_err_q};
  assign ext_rd_addr = addr_q;

  always @* begin
    epoch_ext  = 32'd0;  epoch_ext[EPOCH_W-1:0]  = epoch_q;
    aepoch_ext = 32'd0;  aepoch_ext[EPOCH_W-1:0] = active_epoch;
    case (addr_q)
      8'h80:   bridge_rd = status_word;
      8'h81:   bridge_rd = {30'd0, irq_en_q};
      8'h82:   bridge_rd = epoch_ext;
      8'h83:   bridge_rd = scratch_q;
      8'h84:   bridge_rd = aepoch_ext;
      8'h85:   bridge_rd = 32'd0;
      default: bridge_rd = ext_rd_data;
    endcase
  end

  // ---- regbank client outputs ------------------------------------------------------
  assign reg_wr_en         = (state == R_WR) & ~bridge_r;
  assign reg_wr_addr       = replay_addr[REG_ADDR_W-1:0];
  assign reg_wr_data       = replay_word;
  assign reg_wr_be         = reg_wr_en ? 4'hF : 4'h0;
  assign reg_commit_epoch  = epoch_q;
  assign reg_rd_addr       = rd_addr_q;
  assign reg_rd_sel_shadow = rd_sel_q;

  // ---- single clocked process (repo single-process style) ---------------------------
  always_ff @(posedge clk) begin
    if (rst) begin
      sclk_q <= 3'b000; cs_q <= 3'b111; mosi_q <= 3'b000;
      bit_cnt <= 3'd0; byte_cnt <= {BCW{1'b0}}; shift_q <= 7'd0;
      cmd_q <= 8'd0; addr_q <= 8'd0; len_q <= 8'd0; crc_q <= 8'd0;
      frame_live <= 1'b0; frame_dead <= 1'b0; frame_ok_q <= 1'b0;
      rx_done <= 1'b0; wr_valid_q <= 1'b0;
      pay_buf <= {(PAY_BYTES*8){1'b0}};
      rd_go <= 1'b0; rd_err_q <= 1'b0; tx_done <= 1'b0; tx_trail_q <= 1'b0; pref_en <= 1'b0;
      tx_bit_cnt <= 3'd0; tx_byte_cnt <= {TBW{1'b0}};
      tx_shreg <= 32'd0; rd_word_q <= 32'd0; tx_crc_q <= 8'd0; tx_crc_sh <= 8'd0;
      tx_load_cnt <= {NW{1'b0}}; pidx <= {NW{1'b0}}; pstate <= P_IDLE;
      rd_addr_q <= {REG_ADDR_W{1'b0}}; rd_sel_q <= 1'b0;
      state <= R_IDLE; base_r <= 8'd0; n_r <= {NW{1'b0}}; widx <= {NW{1'b0}};
      commit_r <= 1'b0; bridge_r <= 1'b0; crc_ok_r <= 1'b0;
      irq_en_q <= 2'd0; epoch_q <= {EPOCH_W{1'b0}}; scratch_q <= 32'd0;
      crc_err_q <= 1'b0; proto_err_q <= 1'b0; commit_done_q <= 1'b0;
      reg_commit_req <= 1'b0; spi_miso <= 1'b0; irq_n <= 1'b1;
    end else begin
      // defaults (last assignment wins)
      reg_commit_req <= 1'b0;
      sclk_q <= {sclk_q[1:0], spi_sclk};
      cs_q   <= {cs_q[1:0],   spi_cs_n};
      mosi_q <= {mosi_q[1:0], spi_mosi};
      if (!cs_active) begin
        bit_cnt <= 3'd0; byte_cnt <= {BCW{1'b0}}; shift_q <= 7'd0;
        spi_miso <= 1'b0;
      end else if (!rd_go) begin
        spi_miso <= 1'b0;                       // header / write phase: MISO=0
      end

      // ---- bridge-local write side effects (R_WR cycle, bridge space) --------
      // Placed before RX/TX/CS/commit_applied so simultaneous sets win over W1C.
      if ((state == R_WR) && bridge_r) begin
        case (base_r)
          8'h80: begin                          // STATUS: W1C bits 0,1,5
            if (replay_word[0]) crc_err_q     <= 1'b0;
            if (replay_word[1]) proto_err_q   <= 1'b0;
            if (replay_word[5]) commit_done_q <= 1'b0;
          end
          8'h81: irq_en_q  <= replay_word[1:0];
          8'h82: epoch_q   <= replay_word[EPOCH_W-1:0];
          8'h83: scratch_q <= replay_word;
          default: ;                            // 0x85 COMMIT handled via commit_r
        endcase
      end

      // ---- RX: sample MOSI on detected rising edges -------------------------
      if (sclk_rise && cs_active) begin
        if (!frame_dead && !rx_done) begin
          shift_q <= {shift_q[5:0], mosi_q[2]};
          bit_cnt <= bit_cnt + 3'd1;
          if (bit_cnt == 3'd7) begin
            bit_cnt <= 3'd0;
            byte_cnt <= byte_cnt + 1'b1;
            if (!is_crc_byte) crc_q <= crc8_byte(crc_q, rx_byte);
            if (byte_cnt == 0)      cmd_q  <= rx_byte;
            else if (byte_cnt == 1) addr_q <= rx_byte;
            else if (byte_cnt == 2) begin
              len_q      <= rx_byte;
              frame_ok_q <= frame_ok_fn(cmd_q, addr_q, rx_byte);
              if (!frame_ok_fn(cmd_q, addr_q, rx_byte)) begin
                frame_dead  <= 1'b1;
                proto_err_q <= 1'b1;
              end else if (cmd_q[7]) begin
                pref_en <= 1'b1;                // start read prefetch (word 0)
                pidx    <= {NW{1'b0}};
              end
            end else if (!cmd_q[7] && frame_ok_q &&
                         (32'(byte_cnt) < (3 + 32'(len_q)))) begin
              pay_buf[(byte_cnt - 3)*8 +: 8] <= rx_byte; // payload buffer (no writes yet)
            end
            if (is_crc_byte) begin
              rx_done <= 1'b1;
              if (cmd_q[7]) begin               // read header CRC
                rd_go       <= 1'b1;
                rd_err_q    <= (rx_byte != crc_q) || !frame_ok_q;
                tx_shreg    <= ((rx_byte != crc_q) || !frame_ok_q) ? 32'd0
                                                                  : rd_word_q;
                tx_crc_q    <= ((rx_byte != crc_q) || !frame_ok_q)
                                 ? 8'd0 : crc8_word(8'd0, rd_word_q);
                tx_load_cnt <= tx_load_cnt + 1'b1;   // 0 -> 1 (word 0 loaded)
                tx_bit_cnt  <= 3'd0;
                tx_byte_cnt <= {TBW{1'b0}};
                if (rx_byte != crc_q) crc_err_q <= 1'b1;
              end else begin                    // write frame CRC
                if (rx_byte == crc_q) wr_valid_q <= 1'b1;
                else                  crc_err_q  <= 1'b1;
              end
            end
          end
        end else if (!frame_dead && rx_done && !cmd_q[7]) begin
          // extra clocks after a complete write frame: drop it
          proto_err_q <= 1'b1;
          frame_dead  <= 1'b1;
          wr_valid_q  <= 1'b0;
        end else if (frame_dead && !rx_done && cmd_q[7] &&
                     (bit_cnt == 3'd7) && (byte_cnt >= 3)) begin
          // dead read: keep byte alignment, then stream the 0xFF error marker
          bit_cnt <= 3'd0;
          rx_done <= 1'b1;
          rd_go   <= 1'b1;
          rd_err_q <= 1'b1;
          tx_bit_cnt <= 3'd0; tx_byte_cnt <= {TBW{1'b0}};
        end else if (frame_dead && !rx_done && cmd_q[7]) begin
          bit_cnt <= bit_cnt + 3'd1;
          if (bit_cnt == 3'd7) begin
            bit_cnt <= 3'd0;
            byte_cnt <= byte_cnt + 1'b1;
          end
        end
      end

      // ---- TX: re-drive MISO on detected falling edges (read payload) --------
      if (sclk_fall && cs_active && rd_go && !tx_done) begin
        if (rd_err_q) begin
          spi_miso <= 1'b1;                     // all-0xFF guaranteed-fail marker
        end else if (32'(tx_byte_cnt) < 32'(len_q)) begin
          spi_miso <= tx_shreg[31];
          tx_shreg <= {tx_shreg[30:0], 1'b0};
        end else begin
          spi_miso <= tx_crc_sh[7];
          tx_crc_sh <= {tx_crc_sh[6:0], 1'b0};
        end
        tx_bit_cnt <= tx_bit_cnt + 3'd1;
        if (tx_bit_cnt == 3'd7) begin
          tx_bit_cnt  <= 3'd0;
          tx_byte_cnt <= tx_byte_cnt + 1'b1;
          if ((32'(tx_byte_cnt) == 32'(len_q)) || (32'(tx_byte_cnt) >= PAY_BYTES)) begin
            tx_done <= 1'b1;                    // trailer fully shifted (or cap)
          end else if (!rd_err_q && (tx_byte_cnt[1:0] == 2'd3) &&
                       (32'(tx_byte_cnt) < (32'(len_q) - 1))) begin
            tx_shreg    <= rd_word_q;           // next word (prefetched)
            tx_crc_q    <= crc8_word(tx_crc_q, rd_word_q);
            tx_load_cnt <= tx_load_cnt + 1'b1;
          end
          if (32'(tx_byte_cnt) == (32'(len_q) - 1))
            tx_crc_sh <= rd_err_q ? 8'hFF : tx_crc_q;      // trailer value
        end
      end else if (sclk_fall && cs_active && rd_go && tx_done && !rd_err_q) begin
        if (!tx_trail_q) begin
          tx_trail_q <= 1'b1;                   // absorb Mode-0 trailing SCLK fall of final CRC bit
          spi_miso   <= 1'b0;
        end else begin
          proto_err_q <= 1'b1;                  // extra clocks after read frame
        end
      end

      // ---- read prefetch (regbank readback latency 1, 3-cycle handshake) -----
      case (pstate)
        P_IDLE: if (pref_en && (pidx < nwords) && (pidx <= tx_load_cnt))
                  pstate <= P_ADDR;
        P_ADDR: begin
          rd_addr_q <= pref_addr[REG_ADDR_W-1:0];
          rd_sel_q  <= cmd_q[4];
          pstate    <= P_WAIT;
        end
        P_WAIT: pstate <= P_CAP;
        P_CAP: begin
          rd_word_q <= addr_q[7] ? bridge_rd : reg_rd_data;
          pidx      <= pidx + 1'b1;
          pstate    <= P_IDLE;
        end
        default: pstate <= P_IDLE;
      endcase

      // ---- post-frame replay FSM (writes ONLY here, never during RX) ---------
      case (state)
        R_IDLE: ;                               // started by replay_start below
        R_WR:   state <= R_GAP;                 // reg_wr_en pulses THIS cycle
        R_GAP: begin
          if ((widx + 1'b1) < n_r) begin
            widx  <= widx + 1'b1;
            state <= R_WR;
          end else if (commit_r) begin
            state <= R_COMMIT;
          end else begin
            state <= R_IDLE;
          end
        end
        R_COMMIT: begin
          reg_commit_req <= 1'b1;               // high during R_FIN only
          state          <= R_FIN;
        end
        R_FIN: begin
          epoch_q <= epoch_q + 1'b1;            // AFTER the regbank arm edge
          state   <= R_IDLE;
        end
        default: state <= R_IDLE;
      endcase

      // ---- CS_N edges: frame start / abort / replay launch --------------------
      if (cs_fall) begin
        frame_live <= 1'b1;
        frame_dead <= (state != R_IDLE);        // overlap with replay: reject
        if (state != R_IDLE) proto_err_q <= 1'b1;
        frame_ok_q <= 1'b0; rx_done <= 1'b0; wr_valid_q <= 1'b0;
        cmd_q <= 8'd0; addr_q <= 8'd0; len_q <= 8'd0; crc_q <= 8'd0;
        bit_cnt <= 3'd0; byte_cnt <= {BCW{1'b0}}; shift_q <= 7'd0;
        rd_go <= 1'b0; rd_err_q <= 1'b0; tx_done <= 1'b0; tx_trail_q <= 1'b0; pref_en <= 1'b0;
        tx_bit_cnt <= 3'd0; tx_byte_cnt <= {TBW{1'b0}};
        tx_shreg <= 32'd0; tx_crc_q <= 8'd0; tx_crc_sh <= 8'd0;
        tx_load_cnt <= {NW{1'b0}}; pidx <= {NW{1'b0}}; pstate <= P_IDLE;
      end
      if (cs_rise) begin
        if (frame_live &&
            !(cmd_q[7] ? (tx_done || (rd_go && rd_err_q)) : rx_done))
          proto_err_q <= 1'b1;                  // mid-frame abort: drop everything
        frame_live <= 1'b0;
        wr_valid_q <= 1'b0;
        rd_go      <= 1'b0;
        pref_en    <= 1'b0;
        pstate     <= P_IDLE;
        if (replay_start) begin
          base_r   <= addr_q;
          n_r      <= nwords;
          widx     <= {NW{1'b0}};
          bridge_r <= addr_q[7];
          commit_r <= addr_q[7] ? (addr_q == 8'h85) : cmd_q[5];
          crc_ok_r <= 1'b1;                     // replay only from CRC-valid frame
          state    <= R_WR;
        end
      end

      // ---- sticky status / IRQ ------------------------------------------------
      if (commit_applied) commit_done_q <= 1'b1;
      irq_n <= ~((irq_en_q[0] & (crc_err_q | proto_err_q)) |
                 (irq_en_q[1] & commit_done_q));
    end
  end

`ifdef FORMAL
  `include "spi_ctrl_bridge_formal.sv"
`endif

endmodule

`default_nettype wire
