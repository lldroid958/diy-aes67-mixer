// -----------------------------------------------------------------------------
// gate_b1_m3a_wrapper — Gate B1 hardware wrapper (Digilent Nexys Video, ECO-001).
//   UART cmd FSM -> pattern BRAM -> m3a_pilot_top -> capture BRAM -> UART dump.
// Top-level ports match fpga/constraints/nexys_video_gate_b1.xdc VERBATIM.
// Synthesis utilization/timing: PENDING_MEASUREMENT (AGENTS Sec.2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module gate_b1_m3a_wrapper #(
    parameter int unsigned NUM_CHANNELS        = 4,
    parameter int unsigned N_SRC               = 4,
    parameter int unsigned N_DST               = 4,
    parameter int unsigned DEPTH               = 256,
    parameter int unsigned FS_HZ               = 48000,
    parameter int          COEFF_FRAC          = 33,
    parameter int unsigned SEQ_CYCLES_PER_BAND = 1,
    parameter int unsigned SEQ_CYCLES_PER_MAC  = 1,
    parameter int unsigned RAMP_SAMPLES        = 96,
    parameter int unsigned CLK_HZ              = 100_000_000,
    parameter int unsigned BAUD                = 115_200,
    parameter int unsigned CLK_DIV_OVERRIDE    = 0,
    parameter bit          RST_BTN_ACTIVE_HIGH = 1'b1,
    parameter logic [7:0]  FW_VERSION          = 8'h01
) (
    input  wire logic       clk100,
    input  wire logic       rst_btn,
    input  wire logic [0:0] sw,
    output wire logic [7:0] led,
    output wire logic       uart_txd,
    input  wire logic       uart_rxd
);

  localparam int unsigned SRCW = (N_SRC > 1) ? $clog2(N_SRC) : 1;
  localparam int unsigned DSTW = (N_DST > 1) ? $clog2(N_DST) : 1;
  localparam int unsigned CFGW = ((NUM_CHANNELS > N_DST ? NUM_CHANNELS : N_DST) > 1)
                                 ? $clog2(NUM_CHANNELS > N_DST ? NUM_CHANNELS : N_DST) : 1;
  localparam int unsigned AW   = (DEPTH > 1) ? $clog2(DEPTH) : 1;
  localparam int unsigned SFW  = (N_DST + 7) / 8;
  localparam int unsigned SSW  = (NUM_CHANNELS + 7) / 8;
  localparam int unsigned CAP_BYTES = 3*N_DST + SFW + SSW + 4*NUM_CHANNELS;
  localparam int unsigned CAP_W     = 8*CAP_BYTES;
  localparam int unsigned PAT_W     = NUM_CHANNELS*24;
  localparam int unsigned PAT_BYTES = 3*NUM_CHANNELS;
  localparam int unsigned CW        = COEFF_FRAC + 2;
  localparam int unsigned WDOG_LIMIT = (1 << 20);

  localparam logic [7:0] MAGIC = 8'hB1, PROTO_VER = 8'h01;
  localparam logic [7:0] OP_PING=8'd1, OP_RESET=8'd2, OP_LOAD_CFG=8'd3,
                         OP_LOAD_PATTERN=8'd4, OP_RUN=8'd5, OP_READ_CAPTURE=8'd6,
                         OP_STATUS=8'd7;
  localparam logic [7:0] ST_OK=8'd0, ST_CRC=8'd1, ST_OPCODE=8'd2, ST_LEN=8'd3,
                         ST_RANGE=8'd4, ST_CFG=8'd5, ST_BUSY=8'd6, ST_TIMEOUT=8'd7;

  function automatic logic [7:0] crc8_byte(input logic [7:0] crc, input logic [7:0] data);
    logic [7:0] c; integer i;
    begin
      c = crc ^ data;
      for (i = 0; i < 8; i++) c = c[7] ? ((c << 1) ^ 8'h07) : (c << 1);
      crc8_byte = c;
    end
  endfunction

  logic [1:0] btn_sync = 2'b00;
  logic [1:0] sw_sync  = 2'b00;
  logic [4:0] rst_cnt  = 5'd16;
  logic       cmd_rst_req;
  wire logic  btn_level = RST_BTN_ACTIVE_HIGH ? btn_sync[1] : ~btn_sync[1];
  wire logic  srst = (rst_cnt != 5'd0);
  always_ff @(posedge clk100) begin
    btn_sync <= {btn_sync[0], rst_btn};
    sw_sync  <= {sw_sync[0], sw[0]};
    if (btn_level || cmd_rst_req) rst_cnt <= 5'd16;
    else if (rst_cnt != 5'd0)     rst_cnt <= rst_cnt - 5'd1;
  end

  wire logic       u_rx_valid, u_rx_ferr, u_tx_ready;
  wire logic [7:0] u_rx_data;
  logic            u_tx_valid;
  logic [7:0]      u_tx_data;
  gate_b1_uart_trx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD), .CLK_DIV_OVERRIDE(CLK_DIV_OVERRIDE))
  u_uart (
    .clk(clk100), .rst(srst), .rx_pin(uart_rxd), .tx_pin(uart_txd),
    .rx_valid(u_rx_valid), .rx_data(u_rx_data), .rx_ferr(u_rx_ferr),
    .tx_valid(u_tx_valid), .tx_data(u_tx_data), .tx_ready(u_tx_ready)
  );

  logic [7:0] fifo_mem [0:7];
  logic [2:0] wr_ptr, rd_ptr;
  logic [3:0] fifo_cnt;
  logic       parser_pop, ovfl_pulse;
  wire logic  fifo_empty = (fifo_cnt == 4'd0);
  wire logic  fifo_avail = !fifo_empty && !parser_pop;
  wire logic [7:0] fifo_dout = fifo_mem[rd_ptr];
  always_ff @(posedge clk100) begin
    if (srst) begin wr_ptr <= 3'd0; rd_ptr <= 3'd0; fifo_cnt <= 4'd0; ovfl_pulse <= 1'b0; end
    else begin
      ovfl_pulse <= u_rx_valid && (fifo_cnt == 4'd8);
      if (u_rx_valid && fifo_cnt < 4'd8) begin
        fifo_mem[wr_ptr] <= u_rx_data; wr_ptr <= wr_ptr + 3'd1;
      end
      if (parser_pop && fifo_cnt > 4'd0) rd_ptr <= rd_ptr + 3'd1;
      case ({(u_rx_valid && fifo_cnt < 4'd8), (parser_pop && fifo_cnt > 4'd0)})
        2'b10: fifo_cnt <= fifo_cnt + 4'd1;
        2'b01: fifo_cnt <= fifo_cnt - 4'd1;
        default: ;
      endcase
    end
  end

  logic [NUM_CHANNELS*24-1:0] dut_x;
  logic                       dut_xv, dut_xr, dut_yv, dut_yr;
  wire logic [N_DST*24-1:0]   dut_y;
  wire logic [N_DST-1:0]      dut_sat_flag;
  wire logic [NUM_CHANNELS-1:0] dut_sat_strip;
  wire logic                  dut_sat_any, dut_sat_sticky;
  wire logic [NUM_CHANNELS*25-1:0] dut_gr;
  logic        cfg_we_r, cfg_commit_r, cfg_det_r;
  logic [1:0]  cfg_block_r;
  logic [CFGW-1:0] cfg_chan_r;
  logic [2:0]  cfg_band_r, cfg_addr_r, cfg_ftype_r;
  logic [SRCW-1:0] cfg_src_r;
  logic signed [CW-1:0] cfg_wdata_r;

  m3a_pilot_top #(
      .NUM_CHANNELS(NUM_CHANNELS), .N_SRC(N_SRC), .N_DST(N_DST), .FS_HZ(FS_HZ),
      .COEFF_FRAC(COEFF_FRAC), .SEQ_CYCLES_PER_BAND(SEQ_CYCLES_PER_BAND),
      .SEQ_CYCLES_PER_MAC(SEQ_CYCLES_PER_MAC), .RAMP_SAMPLES(RAMP_SAMPLES)
  ) u_dut (
      .clk(clk100), .rst(srst),
      .x_in(dut_x), .x_valid(dut_xv), .x_ready(dut_xr),
      .y_out(dut_y), .y_valid(dut_yv), .y_ready(dut_yr),
      .sat_flag(dut_sat_flag), .sat_strip(dut_sat_strip), .sat_any(dut_sat_any),
      .sat_sticky(dut_sat_sticky), .sat_clear(1'b0), .gr_meter(dut_gr),
      .hard_mute(1'b0),
      .bypass_eq({NUM_CHANNELS{1'b0}}), .bypass_band({NUM_CHANNELS*5{1'b0}}),
      .bypass_comp({NUM_CHANNELS{1'b0}}),
      .cfg_we(cfg_we_r), .cfg_block(cfg_block_r), .cfg_chan(cfg_chan_r),
      .cfg_band(cfg_band_r), .cfg_src(cfg_src_r), .cfg_addr(cfg_addr_r),
      .cfg_wdata(cfg_wdata_r), .cfg_ftype(cfg_ftype_r), .cfg_det(cfg_det_r),
      .cfg_commit(cfg_commit_r)
  );

  logic [PAT_W-1:0] pat_ram [0:DEPTH-1];
  logic [CAP_W-1:0] cap_ram [0:DEPTH-1];
  logic             pat_we, cap_we;
  logic [AW-1:0]    pat_waddr, pat_raddr, cap_waddr, cap_raddr;
  logic [PAT_W-1:0] pat_wdata, pat_rdata;
  logic [CAP_W-1:0] cap_rdata;
  always_ff @(posedge clk100) if (pat_we) pat_ram[pat_waddr] <= pat_wdata;
  always_ff @(posedge clk100) pat_rdata <= pat_ram[pat_raddr];
  logic [CAP_W-1:0] cap_wdata_build;
  always_ff @(posedge clk100) if (cap_we) cap_ram[cap_waddr] <= cap_wdata_build;
  always_ff @(posedge clk100) cap_rdata <= cap_ram[cap_raddr];

  always_comb begin
    cap_wdata_build = '0;
    for (int d = 0; d < N_DST; d++)
      cap_wdata_build[8*(3*d) +: 24] = dut_y[24*d +: 24];
    for (int d = 0; d < N_DST; d++)
      cap_wdata_build[8*(3*N_DST) + d] = dut_sat_flag[d];
    for (int c = 0; c < NUM_CHANNELS; c++)
      cap_wdata_build[8*(3*N_DST+SFW) + c] = dut_sat_strip[c];
    for (int c = 0; c < NUM_CHANNELS; c++)
      cap_wdata_build[8*(3*N_DST+SFW+SSW+4*c) +: 32] =
          {{7{dut_gr[25*c+24]}}, dut_gr[25*c +: 25]};
  end

  logic [15:0] pat_count, cap_count;
  logic        run_done_sticky, run_timeout;
  logic [7:0]  err_sticky;
  logic        crc_pulse, cfg_pulse, len_pulse, opcode_pulse, busy_pulse, timeout_pulse;
  wire logic   run_active;

  localparam int P_IDLE=0, P_OP=1, P_SEQ=2, P_LENL=3, P_LENH=4, P_PAY=5,
                 P_CRC=6, P_EXEC=7, P_WAIT_RST=8;
  logic [3:0]  p_state;
  logic [7:0]  op_r, seq_r, crc_r, abort_code;
  logic [15:0] len_r, pay_idx;
  logic        abort_r;
  logic [15:0] nrec, rec_done, rec_bidx;
  logic [7:0]  r_cmd, r_block, r_chan, r_band, r_src, r_addr, r_ftype, r_det;
  logic [39:0] r_wdata;
  logic [15:0] pat_start, pat_n, pat_frm, pat_bidx;
  logic [PAT_W-1:0] pat_acc;
  logic [15:0] run_n, rc_start, rc_n;
  logic        route_committed;
  logic        run_start;
  logic        p_resp_req;
  logic [7:0]  p_resp_op, p_resp_seq;
  logic [15:0] p_resp_len, p_resp_capstart, p_resp_capn;
  logic        p_resp_mode;
  logic [7:0]  p_resp_buf [0:15];
  wire logic   p_ack, r_ack, resp_busy;
  logic        r_resp_req;
  logic [7:0]  r_resp_buf [0:15];

  task automatic p_err(input logic [7:0] code);
    p_resp_op <= op_r; p_resp_seq <= seq_r; p_resp_len <= 16'd1;
    p_resp_mode <= 1'b0; p_resp_buf[0] <= code; p_resp_req <= 1'b1;
  endtask

  always_ff @(posedge clk100) begin
    if (srst) begin
      p_state <= P_IDLE[3:0]; op_r <= 8'd0; seq_r <= 8'd0; crc_r <= 8'd0;
      len_r <= 16'd0; pay_idx <= 16'd0; abort_r <= 1'b0; abort_code <= ST_OK;
      nrec <= 16'd0; rec_done <= 16'd0; rec_bidx <= 16'd0;
      r_cmd<=8'd0; r_block<=8'd0; r_chan<=8'd0; r_band<=8'd0; r_src<=8'd0;
      r_addr<=8'd0; r_ftype<=8'd0; r_det<=8'd0; r_wdata<=40'd0;
      pat_start<=16'd0; pat_n<=16'd0; pat_frm<=16'd0; pat_bidx<=16'd0; pat_acc<='0;
      run_n<=16'd0; rc_start<=16'd0; rc_n<=16'd0; route_committed<=1'b0;
      pat_count<=16'd0; run_start<=1'b0; cmd_rst_req<=1'b0;
      cfg_we_r<=1'b0; cfg_commit_r<=1'b0; cfg_block_r<=2'd0; cfg_chan_r<='0;
      cfg_band_r<=3'd0; cfg_src_r<='0; cfg_addr_r<=3'd0; cfg_wdata_r<='0;
      cfg_ftype_r<=3'd0; cfg_det_r<=1'b0;
      p_resp_req<=1'b0; p_resp_op<=8'd0; p_resp_seq<=8'd0; p_resp_len<=16'd0;
      p_resp_mode<=1'b0; p_resp_capstart<=16'd0; p_resp_capn<=16'd0;
      parser_pop<=1'b0; crc_pulse<=1'b0; cfg_pulse<=1'b0; len_pulse<=1'b0;
      opcode_pulse<=1'b0; busy_pulse<=1'b0;
      pat_we<=1'b0; pat_waddr<='0; pat_wdata<='0;
    end else begin
      parser_pop <= 1'b0; run_start <= 1'b0; cmd_rst_req <= 1'b0;
      cfg_we_r <= 1'b0; cfg_commit_r <= 1'b0; pat_we <= 1'b0;
      crc_pulse <= 1'b0; cfg_pulse <= 1'b0; len_pulse <= 1'b0;
      opcode_pulse <= 1'b0; busy_pulse <= 1'b0;
      if (p_resp_req && p_ack) p_resp_req <= 1'b0;
      case (32'(p_state))
        P_IDLE: if (fifo_avail) begin
                  parser_pop <= 1'b1;
                  if (fifo_dout == MAGIC) begin
                    p_state <= P_OP[3:0]; crc_r <= 8'd0; abort_r <= 1'b0;
                  end
                end
        P_OP: if (fifo_avail) begin
                parser_pop <= 1'b1; op_r <= fifo_dout;
                crc_r <= crc8_byte(crc_r, fifo_dout); p_state <= P_SEQ[3:0];
              end
        P_SEQ: if (fifo_avail) begin
                 parser_pop <= 1'b1; seq_r <= fifo_dout;
                 crc_r <= crc8_byte(crc_r, fifo_dout); p_state <= P_LENL[3:0];
               end
        P_LENL: if (fifo_avail) begin
                  parser_pop <= 1'b1; len_r[7:0] <= fifo_dout;
                  crc_r <= crc8_byte(crc_r, fifo_dout); p_state <= P_LENH[3:0];
                end
        P_LENH: if (fifo_avail) begin
                  parser_pop <= 1'b1; len_r[15:8] <= fifo_dout;
                  crc_r <= crc8_byte(crc_r, fifo_dout);
                  pay_idx <= 16'd0; rec_bidx <= 16'd0; rec_done <= 16'd0;
                  pat_bidx <= 16'd0; pat_frm <= 16'd0; pat_acc <= '0;
                  abort_r <= 1'b0; abort_code <= ST_OK;
                  case (op_r)
                    OP_PING, OP_RESET, OP_STATUS:
                      if ({fifo_dout, len_r[7:0]} != 16'd0) begin abort_r<=1'b1; abort_code<=ST_LEN; end
                    OP_RUN:
                      if ({fifo_dout, len_r[7:0]} != 16'd2) begin abort_r<=1'b1; abort_code<=ST_LEN; end
                    OP_READ_CAPTURE:
                      if ({fifo_dout, len_r[7:0]} != 16'd4) begin abort_r<=1'b1; abort_code<=ST_LEN; end
                    OP_LOAD_CFG:
                      if ({fifo_dout, len_r[7:0]} < 16'd2) begin abort_r<=1'b1; abort_code<=ST_LEN; end
                    OP_LOAD_PATTERN: ;
                    default: begin abort_r<=1'b1; abort_code<=ST_OPCODE; end
                  endcase
                  p_state <= ({fifo_dout, len_r[7:0]} == 16'd0) ? P_CRC[3:0] : P_PAY[3:0];
                end
        P_PAY: if (fifo_avail) begin
                 parser_pop <= 1'b1;
                 crc_r <= crc8_byte(crc_r, fifo_dout);
                 case (op_r)
                   OP_LOAD_CFG: begin
                     if (pay_idx == 16'd0) nrec[7:0] <= fifo_dout;
                     else if (pay_idx == 16'd1) begin
                       nrec[15:8] <= fifo_dout;
                       if (len_r != 16'd2 + 16'd13*{fifo_dout, nrec[7:0]}) begin
                         abort_r <= 1'b1; abort_code <= ST_LEN;
                       end
                     end else if (!abort_r) begin
                       case (rec_bidx)
                         0: r_cmd <= fifo_dout;   1: r_block <= fifo_dout;
                         2: r_chan <= fifo_dout;  3: r_band <= fifo_dout;
                         4: r_src <= fifo_dout;   5: r_addr <= fifo_dout;
                         6: r_ftype <= fifo_dout; 7: r_det <= fifo_dout;
                         8: r_wdata[7:0] <= fifo_dout;   9: r_wdata[15:8] <= fifo_dout;
                         10: r_wdata[23:16] <= fifo_dout; 11: r_wdata[31:24] <= fifo_dout;
                         12: begin
                           r_wdata[39:32] <= fifo_dout;
                           if (r_cmd == 8'd1) begin
                             if (r_block > 8'd2 ||
                                 (r_block == 8'd0 && (32'(r_chan) >= NUM_CHANNELS || r_band > 8'd4 || r_addr > 8'd7)) ||
                                 (r_block == 8'd1 && (32'(r_chan) >= NUM_CHANNELS || r_addr > 8'd7)) ||
                                 (r_block == 8'd2 && (32'(r_chan) >= N_DST || 32'(r_src) >= N_SRC ||
                                                      r_addr != 8'd0 || {fifo_dout, r_wdata[31]} != 9'd0))) begin
                               abort_r <= 1'b1; abort_code <= ST_CFG; cfg_pulse <= 1'b1;
                             end else begin
                               cfg_we_r <= 1'b1; cfg_block_r <= r_block[1:0];
                               cfg_chan_r <= r_chan[CFGW-1:0]; cfg_band_r <= r_band[2:0];
                               cfg_src_r <= r_src[SRCW-1:0]; cfg_addr_r <= r_addr[2:0];
                               cfg_ftype_r <= r_ftype[2:0]; cfg_det_r <= r_det[0];
                               cfg_wdata_r <= $signed({fifo_dout[CW-33:0], r_wdata[31:0]});
                             end
                           end else if (r_cmd == 8'd2) begin
                             if (r_block > 8'd2 ||
                                 (r_block == 8'd0 && (32'(r_chan) >= NUM_CHANNELS || r_band > 8'd4)) ||
                                 (r_block == 8'd1 && 32'(r_chan) >= NUM_CHANNELS) ||
                                 (r_block == 8'd2 && route_committed)) begin
                               abort_r <= 1'b1; abort_code <= ST_CFG; cfg_pulse <= 1'b1;
                             end else begin
                               cfg_commit_r <= 1'b1; cfg_block_r <= r_block[1:0];
                               cfg_chan_r <= r_chan[CFGW-1:0]; cfg_band_r <= r_band[2:0];
                               if (r_block == 8'd2) route_committed <= 1'b1;
                             end
                           end else begin
                             abort_r <= 1'b1; abort_code <= ST_CFG; cfg_pulse <= 1'b1;
                           end
                           rec_done <= rec_done + 16'd1;
                         end
                         default: ;
                       endcase
                       rec_bidx <= (rec_bidx == 16'd12) ? 16'd0 : rec_bidx + 16'd1;
                     end
                   end
                   OP_LOAD_PATTERN: begin
                     if (pay_idx == 16'd0) pat_start[7:0] <= fifo_dout;
                     else if (pay_idx == 16'd1) pat_start[15:8] <= fifo_dout;
                     else if (pay_idx == 16'd2) pat_n[7:0] <= fifo_dout;
                     else if (pay_idx == 16'd3) begin
                       pat_n[15:8] <= fifo_dout;
                       if (len_r != 16'd4 + PAT_BYTES[15:0]*{fifo_dout, pat_n[7:0]} ||
                           ({fifo_dout, pat_n[7:0]} == 16'd0) ||
                           (32'(pat_start) + 32'({fifo_dout, pat_n[7:0]}) > DEPTH)) begin
                         abort_r <= 1'b1; abort_code <= ST_RANGE;
                       end
                     end else if (!abort_r) begin
                       if (32'(pat_bidx) == PAT_BYTES-1) begin
                         pat_we <= 1'b1;
                         pat_waddr <= AW'(pat_start + pat_frm);
                         pat_wdata <= pat_acc;
                         pat_wdata[8*pat_bidx +: 8] <= fifo_dout;
                         pat_frm <= pat_frm + 16'd1; pat_bidx <= 16'd0; pat_acc <= '0;
                       end else begin
                         pat_acc[8*pat_bidx +: 8] <= fifo_dout;
                         pat_bidx <= pat_bidx + 16'd1;
                       end
                     end
                   end
                   OP_RUN: begin
                     if (pay_idx == 16'd0) run_n[7:0] <= fifo_dout;
                     else run_n[15:8] <= fifo_dout;
                   end
                   OP_READ_CAPTURE: begin
                     if (pay_idx == 16'd0) rc_start[7:0] <= fifo_dout;
                     else if (pay_idx == 16'd1) rc_start[15:8] <= fifo_dout;
                     else if (pay_idx == 16'd2) rc_n[7:0] <= fifo_dout;
                     else rc_n[15:8] <= fifo_dout;
                   end
                   default: ;
                 endcase
                 pay_idx <= pay_idx + 16'd1;
                 if (pay_idx == len_r - 16'd1) p_state <= P_CRC[3:0];
               end
        P_CRC: if (fifo_avail) begin
                 parser_pop <= 1'b1;
                 if (fifo_dout != crc_r) begin
                   crc_pulse <= 1'b1; p_err(ST_CRC); p_state <= P_IDLE[3:0];
                 end else if (abort_r) begin
                   if (abort_code == ST_CFG) cfg_pulse <= 1'b1;
                   else if (abort_code == ST_OPCODE) opcode_pulse <= 1'b1;
                   else len_pulse <= 1'b1;
                   p_err(abort_code); p_state <= P_IDLE[3:0];
                 end else p_state <= P_EXEC[3:0];
               end
        P_EXEC: begin
                 p_resp_op <= op_r; p_resp_seq <= seq_r; p_resp_mode <= 1'b0;
                 p_resp_req <= 1'b1;
                 case (op_r)
                   OP_PING: begin
                     p_resp_len <= 16'd9;
                     p_resp_buf[0]<=ST_OK; p_resp_buf[1]<=MAGIC; p_resp_buf[2]<=PROTO_VER;
                     p_resp_buf[3]<=NUM_CHANNELS[7:0]; p_resp_buf[4]<=N_SRC[7:0];
                     p_resp_buf[5]<=N_DST[7:0]; p_resp_buf[6]<=DEPTH[7:0];
                     p_resp_buf[7]<=DEPTH[15:8]; p_resp_buf[8]<=8'(FS_HZ/1000);
                   end
                   OP_RESET: begin p_resp_len <= 16'd1; p_resp_buf[0]<=ST_OK; end
                   OP_STATUS: begin
                     p_resp_len <= 16'd9;
                     p_resp_buf[0]<=ST_OK; p_resp_buf[1]<=(run_active?8'd1:8'd0);
                     p_resp_buf[2]<=pat_count[7:0]; p_resp_buf[3]<=pat_count[15:8];
                     p_resp_buf[4]<=cap_count[7:0]; p_resp_buf[5]<=cap_count[15:8];
                     p_resp_buf[6]<=err_sticky; p_resp_buf[7]<={7'd0,dut_sat_sticky};
                     p_resp_buf[8]<={7'd0,sw_sync[1]};
                   end
                   OP_LOAD_CFG: begin
                     p_resp_len <= 16'd3; p_resp_buf[0]<=ST_OK;
                     p_resp_buf[1]<=rec_done[7:0]; p_resp_buf[2]<=rec_done[15:8];
                   end
                   OP_LOAD_PATTERN: begin
                     p_resp_len <= 16'd3; p_resp_buf[0]<=ST_OK;
                     if (pat_start + pat_n > pat_count) pat_count <= pat_start + pat_n;
                     p_resp_buf[1]<=8'((pat_start+pat_n>pat_count)?(pat_start+pat_n):pat_count);
                     p_resp_buf[2]<=8'd0;
                   end
                   OP_READ_CAPTURE: begin
                     if (rc_n == 16'd0 || rc_start + rc_n > cap_count) begin
                       p_resp_len <= 16'd1; p_resp_buf[0]<=ST_RANGE; len_pulse <= 1'b1;
                     end else begin
                       p_resp_len <= 16'd5 + CAP_BYTES[15:0]*rc_n; p_resp_mode <= 1'b1;
                       p_resp_capstart <= rc_start; p_resp_capn <= rc_n;
                       p_resp_buf[0]<=ST_OK; p_resp_buf[1]<=rc_start[7:0];
                       p_resp_buf[2]<=rc_start[15:8]; p_resp_buf[3]<=rc_n[7:0];
                       p_resp_buf[4]<=rc_n[15:8];
                     end
                   end
                   OP_RUN: begin
                     p_resp_req <= 1'b0;
                     if (run_active) begin
                       p_resp_req <= 1'b1; p_resp_len <= 16'd1;
                       p_resp_buf[0]<=ST_BUSY; busy_pulse <= 1'b1;
                     end else if (run_n == 16'd0 || 32'(run_n) > DEPTH ||
                                  (sw_sync[1] == 1'b0 && run_n > pat_count)) begin
                       p_resp_req <= 1'b1; p_resp_len <= 16'd1;
                       p_resp_buf[0]<=ST_RANGE; len_pulse <= 1'b1;
                     end else begin
                       run_start <= 1'b1; p_state <= P_IDLE[3:0];
                     end
                   end
                   default: begin p_resp_len <= 16'd1; p_resp_buf[0]<=ST_OPCODE; end
                 endcase
                 if (p_resp_req && p_ack) begin
                   p_resp_req <= 1'b0;
                   p_state <= (op_r == OP_RESET) ? P_WAIT_RST[3:0] : P_IDLE[3:0];
                 end
               end
        P_WAIT_RST: if (!resp_busy) begin
                      cmd_rst_req <= 1'b1; p_state <= P_IDLE[3:0];
                    end
        default: p_state <= P_IDLE[3:0];
      endcase
    end
  end

  localparam int RS_IDLE=0, RS_RUN=1, RS_DONE=2;
  localparam int IP_INIT=0, IP_WAIT=1, IP_PRESENT=2, IP_OFF=3;
  logic [1:0]  run_state, in_phase;
  logic [15:0] run_n_reg, sent, rd_addr;
  logic [20:0] wdog;
  logic        sat_seen;
  wire logic   cap_fire = dut_yv && (run_state != RS_IDLE[1:0]);
  wire logic   in_fire  = dut_xv && dut_xr;
  assign run_active = (run_state != RS_IDLE[1:0]);
  assign dut_yr = run_active;
  assign dut_xv = (run_state == RS_RUN[1:0]) && (in_phase == IP_PRESENT[1:0])
                  && (sent < run_n_reg);
  logic [PAT_W-1:0] bist_w;
  always_comb begin
    bist_w = '0;
    for (int c = 0; c < NUM_CHANNELS; c++)
      bist_w[24*c +: 24] = 24'(sent*32'd1664525 + c*32'd1013904223 + 32'd12345);
  end
  assign dut_x = dut_xv ? ((sw_sync[1] == 1'b1) ? bist_w : pat_rdata) : '0;
  assign cap_we = cap_fire;
  assign cap_waddr = cap_count[AW-1:0];

  always_ff @(posedge clk100) begin
    if (srst) begin
      run_state <= RS_IDLE[1:0]; in_phase <= IP_INIT[1:0];
      run_n_reg <= 16'd0; sent <= 16'd0; rd_addr <= 16'd0; wdog <= 21'd0;
      cap_count <= 16'd0; sat_seen <= 1'b0; run_done_sticky <= 1'b0; run_timeout <= 1'b0;
      timeout_pulse <= 1'b0; r_resp_req <= 1'b0;
      pat_raddr <= '0;
      r_resp_buf[0]<=8'd0; r_resp_buf[1]<=8'd0; r_resp_buf[2]<=8'd0; r_resp_buf[3]<=8'd0;
    end else begin
      timeout_pulse <= 1'b0;
      case (32'(run_state))
        RS_IDLE: begin
          r_resp_req <= 1'b0;
          if (run_start) begin
            run_n_reg <= run_n; sent <= 16'd0; rd_addr <= 16'd0; wdog <= 21'd0;
            cap_count <= 16'd0; sat_seen <= 1'b0; run_timeout <= 1'b0;
            run_done_sticky <= 1'b0; in_phase <= IP_INIT[1:0];
            run_state <= RS_RUN[1:0];
          end
        end
        RS_RUN: begin
          if (cap_fire) begin
            cap_count <= cap_count + 16'd1;
            sat_seen <= sat_seen | (|dut_sat_flag) | (|dut_sat_strip);
          end
          if (in_fire || cap_fire) wdog <= 21'd0; else wdog <= wdog + 21'd1;
          if (sent < run_n_reg) begin
            case (32'(in_phase))
              IP_INIT: begin
                         if (sw_sync[1] == 1'b1) in_phase <= IP_PRESENT[1:0];
                         else begin pat_raddr <= rd_addr[AW-1:0]; in_phase <= IP_WAIT[1:0]; end
                       end
              IP_WAIT: in_phase <= IP_PRESENT[1:0];
              IP_PRESENT: if (in_fire) begin
                            sent <= sent + 16'd1; rd_addr <= rd_addr + 16'd1;
                            in_phase <= (sent + 16'd1 >= run_n_reg) ? IP_OFF[1:0] : IP_INIT[1:0];
                          end
              default: ;
            endcase
          end
          if ((cap_count + (cap_fire ? 16'd1 : 16'd0)) == run_n_reg)
            run_state <= RS_DONE[1:0];
          if (wdog >= WDOG_LIMIT[20:0]) begin
            run_timeout <= 1'b1; timeout_pulse <= 1'b1; run_state <= RS_DONE[1:0];
          end
        end
        RS_DONE: begin
          r_resp_req <= 1'b1;
          r_resp_buf[0] <= run_timeout ? ST_TIMEOUT : ST_OK;
          r_resp_buf[1] <= cap_count[7:0]; r_resp_buf[2] <= cap_count[15:8];
          r_resp_buf[3] <= {7'd0, dut_sat_sticky};
          if (r_ack) begin
            r_resp_req <= 1'b0; run_done_sticky <= 1'b1; run_state <= RS_IDLE[1:0];
          end
        end
        default: run_state <= RS_IDLE[1:0];
      endcase
    end
  end

  localparam int RE_IDLE=0, RE_HDR=1, RE_PAY=2, RE_CRC=3, RE_GAP=4;
  localparam int C_INIT=0, C_WAIT=1, C_EMIT=2;
  logic [2:0]  re_state;
  logic [2:0]  hdr_idx;
  logic [15:0] re_pay_idx, re_len, re_capstart, re_capn, cap_fi, cap_bi;
  logic [7:0]  re_crc, re_op, re_seq;
  logic        re_mode;
  logic [7:0]  re_buf [0:15];
  logic [1:0]  cap_phase;
  logic [4:0]  gap_cnt;
  logic        resp_busy_r;
  assign resp_busy = resp_busy_r;
  wire logic resp_accept = (p_resp_req || r_resp_req) && !resp_busy_r;
  assign p_ack = resp_accept && p_resp_req;
  assign r_ack = resp_accept && !p_resp_req && r_resp_req;
  logic [7:0] hdr_byte;
  always_comb begin
    case (hdr_idx)
      3'd0: hdr_byte = MAGIC;
      3'd1: hdr_byte = re_op | 8'h80;
      3'd2: hdr_byte = re_seq;
      3'd3: hdr_byte = re_len[7:0];
      default: hdr_byte = re_len[15:8];
    endcase
  end
  logic [7:0] pay_byte;
  always_comb begin
    if (re_mode == 1'b0) pay_byte = re_buf[re_pay_idx[3:0]];
    else if (re_pay_idx < 16'd5) pay_byte = re_buf[re_pay_idx[3:0]];
    else pay_byte = cap_rdata[8*cap_bi +: 8];
  end

  always_ff @(posedge clk100) begin
    if (srst) begin
      re_state <= RE_IDLE[2:0]; hdr_idx <= 3'd0; re_pay_idx <= 16'd0;
      re_crc <= 8'd0; re_op <= 8'd0; re_seq <= 8'd0; re_len <= 16'd0; re_mode <= 1'b0;
      re_capstart <= 16'd0; re_capn <= 16'd0; cap_fi <= 16'd0; cap_bi <= 16'd0;
      cap_phase <= C_INIT[1:0]; gap_cnt <= 5'd0; resp_busy_r <= 1'b0;
      u_tx_valid <= 1'b0; u_tx_data <= 8'd0; cap_raddr <= '0;
    end else begin
      case (32'(re_state))
        RE_IDLE: begin
          u_tx_valid <= 1'b0;
          if (resp_accept) begin
            resp_busy_r <= 1'b1; re_crc <= 8'd0; hdr_idx <= 3'd0; re_pay_idx <= 16'd0;
            cap_phase <= C_INIT[1:0]; cap_fi <= 16'd0; cap_bi <= 16'd0;
            if (p_resp_req) begin
              re_op <= p_resp_op; re_seq <= p_resp_seq; re_len <= p_resp_len;
              re_mode <= p_resp_mode; re_capstart <= p_resp_capstart; re_capn <= p_resp_capn;
              for (int i = 0; i < 16; i++) re_buf[i] <= p_resp_buf[i];
            end else begin
              re_op <= OP_RUN; re_seq <= seq_r; re_len <= 16'd4; re_mode <= 1'b0;
              for (int i = 0; i < 16; i++) re_buf[i] <= r_resp_buf[i];
            end
            re_state <= RE_HDR[2:0];
          end
        end
        RE_HDR: begin
          if (u_tx_valid && u_tx_ready) begin
            u_tx_valid <= 1'b0;
            if (hdr_idx >= 3'd1) re_crc <= crc8_byte(re_crc, hdr_byte);
            if (hdr_idx == 3'd4) begin re_state <= RE_PAY[2:0]; hdr_idx <= 3'd0; end
            else hdr_idx <= hdr_idx + 3'd1;
          end else if (!u_tx_valid && u_tx_ready) begin
            u_tx_valid <= 1'b1; u_tx_data <= hdr_byte;
          end
        end
        RE_PAY: begin
          if (re_mode == 1'b1 && re_pay_idx >= 16'd5) begin
            case (32'(cap_phase))
              C_INIT: begin u_tx_valid <= 1'b0; cap_raddr <= AW'(re_capstart+cap_fi); cap_phase <= C_WAIT[1:0]; end
              C_WAIT: begin u_tx_valid <= 1'b0; cap_bi <= 16'd0; cap_phase <= C_EMIT[1:0]; end
              C_EMIT: begin
                if (u_tx_valid && u_tx_ready) begin
                  u_tx_valid <= 1'b0;
                  re_crc <= crc8_byte(re_crc, pay_byte);
                  if (re_pay_idx == re_len - 16'd1) re_state <= RE_CRC[2:0];
                  else begin
                    re_pay_idx <= re_pay_idx + 16'd1;
                    if (32'(cap_bi) == CAP_BYTES-1) begin cap_fi <= cap_fi + 16'd1; cap_phase <= C_INIT[1:0]; end
                    else cap_bi <= cap_bi + 16'd1;
                  end
                end else if (!u_tx_valid && u_tx_ready) begin
                  u_tx_valid <= 1'b1; u_tx_data <= pay_byte;
                end
              end
              default: ;
            endcase
          end else begin
            if (u_tx_valid && u_tx_ready) begin
              u_tx_valid <= 1'b0;
              re_crc <= crc8_byte(re_crc, pay_byte);
              if (re_pay_idx == re_len - 16'd1) re_state <= RE_CRC[2:0];
              else re_pay_idx <= re_pay_idx + 16'd1;
            end else if (!u_tx_valid && u_tx_ready) begin
              u_tx_valid <= 1'b1; u_tx_data <= pay_byte;
            end
          end
        end
        RE_CRC: begin
          if (u_tx_valid && u_tx_ready) begin
            u_tx_valid <= 1'b0; re_state <= RE_GAP[2:0]; gap_cnt <= 5'd0;
          end else if (!u_tx_valid && u_tx_ready) begin
            u_tx_valid <= 1'b1; u_tx_data <= re_crc;
          end
        end
        RE_GAP: begin
          u_tx_valid <= 1'b0;
          if (u_tx_ready) begin
            if (gap_cnt == 5'd15) begin resp_busy_r <= 1'b0; re_state <= RE_IDLE[2:0]; end
            else gap_cnt <= gap_cnt + 5'd1;
          end
        end
        default: re_state <= RE_IDLE[2:0];
      endcase
    end
  end

  logic [25:0] hb;
  logic [21:0] rx_act, tx_act;
  always_ff @(posedge clk100) begin
    if (srst) begin
      err_sticky <= 8'd0; hb <= 26'd0; rx_act <= 22'd0; tx_act <= 22'd0;
    end else begin
      hb <= hb + 26'd1;
      err_sticky[0] <= err_sticky[0] | crc_pulse;
      err_sticky[1] <= err_sticky[1] | u_rx_ferr;
      err_sticky[2] <= err_sticky[2] | cfg_pulse;
      err_sticky[3] <= err_sticky[3] | len_pulse;
      err_sticky[4] <= err_sticky[4] | timeout_pulse;
      err_sticky[5] <= err_sticky[5] | ovfl_pulse;
      err_sticky[6] <= err_sticky[6] | opcode_pulse;
      err_sticky[7] <= err_sticky[7] | busy_pulse;
      if (u_rx_valid) rx_act <= 22'h3FFFFF; else if (rx_act != 0) rx_act <= rx_act - 22'd1;
      if (u_tx_valid && u_tx_ready) tx_act <= 22'h3FFFFF; else if (tx_act != 0) tx_act <= tx_act - 22'd1;
    end
  end
  assign led[0] = hb[25];
  assign led[1] = (rx_act != 22'd0);
  assign led[2] = (tx_act != 22'd0);
  assign led[3] = run_active | resp_busy;
  assign led[4] = run_done_sticky;
  assign led[5] = |err_sticky;
  assign led[6] = dut_sat_sticky;
  assign led[7] = sw_sync[1];

endmodule

`default_nettype wire
