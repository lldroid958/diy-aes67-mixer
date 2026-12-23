// -----------------------------------------------------------------------------
// tb_gate_b1_wrapper — 4-state Icarus end-to-end test of gate_b1_m3a_wrapper.
// Results: PENDING CI (no iverilog on this Windows host).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_gate_b1_wrapper;

  localparam integer NC = 4, NS = 4, ND = 4, DEPTH = 256;
  localparam integer DIV = 16;
  localparam integer NFR = 16;
  localparam integer CAP_BYTES = 3*ND + (ND+7)/8 + (NC+7)/8 + 4*NC;

  logic clk = 1'b0;
  always #5 clk = ~clk;

  logic rst_btn = 1'b1;
  logic [0:0] sw = 1'b0;
  logic uart_rxd = 1'b1;
  wire  uart_txd;
  wire  [7:0] led;

  gate_b1_m3a_wrapper #(
      .NUM_CHANNELS(NC), .N_SRC(NS), .N_DST(ND), .DEPTH(DEPTH), .FS_HZ(48000),
      .COEFF_FRAC(33), .SEQ_CYCLES_PER_BAND(1), .SEQ_CYCLES_PER_MAC(1),
      .RAMP_SAMPLES(96), .CLK_HZ(100_000_000), .BAUD(115_200),
      .CLK_DIV_OVERRIDE(DIV), .RST_BTN_ACTIVE_HIGH(1'b1)
  ) dut (
      .clk100(clk), .rst_btn(rst_btn), .sw(sw), .led(led),
      .uart_txd(uart_txd), .uart_rxd(uart_rxd)
  );

  integer errors = 0;
  logic checks_en = 1'b0;

  always @(posedge clk) begin
    if (checks_en) begin
      if ((^{led, uart_txd}) === 1'bx) begin
        errors = errors + 1; $display("FAIL: X/Z on led/uart_txd @%0t", $time);
      end
    end
  end

  reg signed [34:0] eq_act [0:39];
  reg signed [34:0] cp_act [0:7];
  reg [31:0]        rt_act [0:15];
  reg signed [23:0] exp_y  [0:63];
  reg signed [24:0] exp_gr [0:63];
  reg [3:0]         exp_f  [0:15];
  reg [3:0]         exp_s  [0:15];

  initial begin
    eq_act[0]=35'sd8558189696; eq_act[1]=35'sd22405339; eq_act[2]=35'sd5622112; eq_act[3]=35'sd759257406;
    eq_act[4]=35'sd0; eq_act[5]=35'sd0; eq_act[6]=35'sd0; eq_act[7]=35'sd536870912;
    eq_act[8]=35'sd8432378848; eq_act[9]=35'sd110385886; eq_act[10]=35'sd28112101; eq_act[11]=35'sd759257406;
    eq_act[12]=35'sd0; eq_act[13]=35'sd0; eq_act[14]=35'sd0; eq_act[15]=35'sd536870912;
    eq_act[16]=35'sd8282906490; eq_act[17]=35'sd542890374; eq_act[18]=35'sd140753515; eq_act[19]=35'sd268435456;
    eq_act[20]=35'sd0; eq_act[21]=35'sd0; eq_act[22]=35'sd0; eq_act[23]=35'sd536870912;
    eq_act[24]=35'sd5921080071; eq_act[25]=35'sd1586548623; eq_act[26]=35'sd575416509; eq_act[27]=35'sd759257406;
    eq_act[28]=35'sd0; eq_act[29]=35'sd0; eq_act[30]=35'sd0; eq_act[31]=35'sd536870912;
    eq_act[32]=35'sd2515923598; eq_act[33]=35'sd2515923598; eq_act[34]=35'sd2147483648; eq_act[35]=35'sd759257406;
    eq_act[36]=35'sd0; eq_act[37]=35'sd0; eq_act[38]=35'sd0; eq_act[39]=35'sd536870912;
    cp_act[0]=-35'sd655360; cp_act[1]=35'sd196608; cp_act[2]=35'sd1610612736; cp_act[3]=35'sd134217728;
    cp_act[4]=35'sd44276428; cp_act[5]=35'sd4469267; cp_act[6]=35'sd4469267; cp_act[7]=35'sd0;
    rt_act[0]=32'd1073741824; rt_act[1]=32'd536870912; rt_act[2]=32'd0; rt_act[3]=32'd0;
    rt_act[4]=32'd0; rt_act[5]=32'd0; rt_act[6]=32'd1073741824; rt_act[7]=32'd0;
    rt_act[8]=32'd0; rt_act[9]=32'd0; rt_act[10]=32'd0; rt_act[11]=32'd1073741824;
    rt_act[12]=32'd268435456; rt_act[13]=32'd0; rt_act[14]=32'd0; rt_act[15]=32'd805306368;
    exp_y[0]=-24'sd8388607; exp_y[1]=-24'sd8039150; exp_y[2]=-24'sd8031706; exp_y[3]=-24'sd8037332;
    exp_y[4]=-24'sd8388607; exp_y[5]=-24'sd7612067; exp_y[6]=-24'sd7605087; exp_y[7]=-24'sd7610362;
    exp_y[8]=-24'sd8388607; exp_y[9]=-24'sd7213047; exp_y[10]=-24'sd7206342; exp_y[11]=-24'sd7211370;
    exp_y[12]=-24'sd8388607; exp_y[13]=-24'sd6839702; exp_y[14]=-24'sd6833400; exp_y[15]=-24'sd6838162;
    exp_y[16]=-24'sd8388607; exp_y[17]=-24'sd6490266; exp_y[18]=-24'sd6484198; exp_y[19]=-24'sd6488713;
    exp_y[20]=-24'sd8388607; exp_y[21]=-24'sd6162688; exp_y[22]=-24'sd6156970; exp_y[23]=-24'sd6161225;
    exp_y[24]=-24'sd8388607; exp_y[25]=-24'sd5855243; exp_y[26]=-24'sd5849856; exp_y[27]=-24'sd5853896;
    exp_y[28]=-24'sd8362868; exp_y[29]=-24'sd5566647; exp_y[30]=-24'sd5561440; exp_y[31]=-24'sd5565315;
    exp_y[32]=-24'sd7955142; exp_y[33]=-24'sd5295220; exp_y[34]=-24'sd5290293; exp_y[35]=-24'sd5293987;
    exp_y[36]=-24'sd7571523; exp_y[37]=-24'sd5039918; exp_y[38]=-24'sd5035258; exp_y[39]=-24'sd5038752;
    exp_y[40]=-24'sd7210179; exp_y[41]=-24'sd4799251; exp_y[42]=-24'sd4794838; exp_y[43]=-24'sd4798202;
    exp_y[44]=-24'sd6869562; exp_y[45]=-24'sd4572627; exp_y[46]=-24'sd4568336; exp_y[47]=-24'sd4571528;
    exp_y[48]=-24'sd6548127; exp_y[49]=-24'sd4358540; exp_y[50]=-24'sd4354466; exp_y[51]=-24'sd4357543;
    exp_y[52]=-24'sd6244346; exp_y[53]=-24'sd4156357; exp_y[54]=-24'sd4152395; exp_y[55]=-24'sd4155343;
    exp_y[56]=-24'sd5957235; exp_y[57]=-24'sd3965205; exp_y[58]=-24'sd3961432; exp_y[59]=-24'sd3964261;
    exp_y[60]=-24'sd5685403; exp_y[61]=-24'sd3784275; exp_y[62]=-24'sd3780596; exp_y[63]=-24'sd3783314;
    exp_gr[0]=25'sd10111; exp_gr[1]=25'sd10107; exp_gr[2]=25'sd10103; exp_gr[3]=25'sd10099;
    exp_gr[4]=25'sd19926; exp_gr[5]=25'sd19917; exp_gr[6]=25'sd19909; exp_gr[7]=25'sd19901;
    exp_gr[8]=25'sd29448; exp_gr[9]=25'sd29435; exp_gr[10]=25'sd29423; exp_gr[11]=25'sd29411;
    exp_gr[12]=25'sd38683; exp_gr[13]=25'sd38666; exp_gr[14]=25'sd38650; exp_gr[15]=25'sd38633;
    exp_gr[16]=25'sd47634; exp_gr[17]=25'sd47614; exp_gr[18]=25'sd47593; exp_gr[19]=25'sd47573;
    exp_gr[20]=25'sd56308; exp_gr[21]=25'sd56283; exp_gr[22]=25'sd56259; exp_gr[23]=25'sd56234;
    exp_gr[24]=25'sd64707; exp_gr[25]=25'sd64679; exp_gr[26]=25'sd64650; exp_gr[27]=25'sd64622;
    exp_gr[28]=25'sd72837; exp_gr[29]=25'sd72804; exp_gr[30]=25'sd72772; exp_gr[31]=25'sd72739;
    exp_gr[32]=25'sd80700; exp_gr[33]=25'sd80664; exp_gr[34]=25'sd80627; exp_gr[35]=25'sd80591;
    exp_gr[36]=25'sd88302; exp_gr[37]=25'sd88261; exp_gr[38]=25'sd88221; exp_gr[39]=25'sd88180;
    exp_gr[40]=25'sd95645; exp_gr[41]=25'sd95600; exp_gr[42]=25'sd95556; exp_gr[43]=25'sd95511;
    exp_gr[44]=25'sd102733; exp_gr[45]=25'sd102684; exp_gr[46]=25'sd102636; exp_gr[47]=25'sd102588;
    exp_gr[48]=25'sd109570; exp_gr[49]=25'sd109517; exp_gr[50]=25'sd109465; exp_gr[51]=25'sd109413;
    exp_gr[52]=25'sd116159; exp_gr[53]=25'sd116102; exp_gr[54]=25'sd116046; exp_gr[55]=25'sd115990;
    exp_gr[56]=25'sd122502; exp_gr[57]=25'sd122442; exp_gr[58]=25'sd122382; exp_gr[59]=25'sd122322;
    exp_gr[60]=25'sd128604; exp_gr[61]=25'sd128540; exp_gr[62]=25'sd128476; exp_gr[63]=25'sd128411;
    exp_f[0]=4'd1; exp_f[1]=4'd1; exp_f[2]=4'd1; exp_f[3]=4'd1; exp_f[4]=4'd1; exp_f[5]=4'd1;
    exp_f[6]=4'd1; exp_f[7]=4'd0; exp_f[8]=4'd0; exp_f[9]=4'd0; exp_f[10]=4'd0; exp_f[11]=4'd0;
    exp_f[12]=4'd0; exp_f[13]=4'd0; exp_f[14]=4'd0; exp_f[15]=4'd0;
    exp_s[0]=4'd0; exp_s[1]=4'd0; exp_s[2]=4'd0; exp_s[3]=4'd0; exp_s[4]=4'd0; exp_s[5]=4'd0;
    exp_s[6]=4'd0; exp_s[7]=4'd0; exp_s[8]=4'd0; exp_s[9]=4'd0; exp_s[10]=4'd0; exp_s[11]=4'd0;
    exp_s[12]=4'd0; exp_s[13]=4'd0; exp_s[14]=4'd0; exp_s[15]=4'd0;
  end

  reg [7:0] pbuf [0:65535];
  integer plen, cfg_nrec, rlen;
  reg [7:0] rbuf [0:65535];
  reg [7:0] rop, rseq;

  function automatic [7:0] crc8_byte(input [7:0] crc, input [7:0] data);
    reg [7:0] c; integer i;
    begin
      c = crc ^ data;
      for (i = 0; i < 8; i = i + 1) c = c[7] ? ((c << 1) ^ 8'h07) : (c << 1);
      crc8_byte = c;
    end
  endfunction

  function automatic integer stim_word(input integer f, input integer c);
    stim_word = ((c*7919 + f*104729 + 12345) % 16777215) - 8388607;
  endfunction

  function automatic integer clamp24(input integer v);
    clamp24 = (v > 8388607) ? 8388607 : ((v < -8388607) ? -8388607 : v);
  endfunction

  task automatic uart_tx_byte(input [7:0] b);
    integer k;
    begin
      @(negedge clk); uart_rxd = 1'b0;
      repeat (DIV) @(negedge clk);
      for (k = 0; k < 8; k = k + 1) begin uart_rxd = b[k]; repeat (DIV) @(negedge clk); end
      uart_rxd = 1'b1; repeat (DIV) @(negedge clk);
      repeat (2) @(negedge clk);
    end
  endtask

  task automatic uart_rx_byte(output [7:0] b);
    integer k;
    begin
      @(negedge uart_txd);
      repeat (DIV/2) @(posedge clk); #1;
      if (uart_txd !== 1'b0) begin errors = errors + 1; $display("FAIL: bad start bit @%0t", $time); end
      for (k = 0; k < 8; k = k + 1) begin
        repeat (DIV) @(posedge clk); #1; b[k] = uart_txd;
      end
      repeat (DIV) @(posedge clk); #1;
      if (uart_txd !== 1'b1) begin errors = errors + 1; $display("FAIL: bad stop bit @%0t", $time); end
    end
  endtask

  task automatic send_pkt(input [7:0] op, input [7:0] seq, input integer n);
    integer i; reg [7:0] c;
    begin
      uart_tx_byte(8'hB1); uart_tx_byte(op); uart_tx_byte(seq);
      uart_tx_byte(n & 8'hFF); uart_tx_byte((n >> 8) & 8'hFF);
      c = crc8_byte(8'h00, op); c = crc8_byte(c, seq);
      c = crc8_byte(c, n & 8'hFF); c = crc8_byte(c, (n >> 8) & 8'hFF);
      for (i = 0; i < n; i = i + 1) begin uart_tx_byte(pbuf[i]); c = crc8_byte(c, pbuf[i]); end
      uart_tx_byte(c);
    end
  endtask

  task automatic recv_pkt;
    integer i; reg [7:0] c, magic, ll, lh, btmp;
    begin
      uart_rx_byte(magic);
      if (magic !== 8'hB1) begin errors = errors + 1; $display("FAIL: resp magic %02x @%0t", magic, $time); end
      uart_rx_byte(rop); uart_rx_byte(rseq); uart_rx_byte(ll); uart_rx_byte(lh);
      rlen = ll | (lh << 8);
      c = crc8_byte(8'h00, rop); c = crc8_byte(c, rseq);
      c = crc8_byte(c, ll); c = crc8_byte(c, lh);
      for (i = 0; i < rlen; i = i + 1) begin uart_rx_byte(btmp); rbuf[i] = btmp; c = crc8_byte(c, btmp); end
      uart_rx_byte(magic);
      if (magic !== c) begin errors = errors + 1; $display("FAIL: resp CRC got %02x exp %02x @%0t", magic, c, $time); end
    end
  endtask

  task automatic expect_resp(input [7:0] op, input [7:0] seq, input [7:0] status);
    begin
      recv_pkt;
      if (rop !== (op | 8'h80)) begin errors = errors + 1; $display("FAIL: resp op %02x exp %02x", rop, op|8'h80); end
      if (rseq !== seq) begin errors = errors + 1; $display("FAIL: resp seq %0d exp %0d", rseq, seq); end
      if (rbuf[0] !== status) begin errors = errors + 1; $display("FAIL: resp status %0d exp %0d", rbuf[0], status); end
    end
  endtask

  task automatic cfg_begin; begin plen = 2; cfg_nrec = 0; end endtask
  task automatic cfg_end;
    begin pbuf[0] = cfg_nrec & 8'hFF; pbuf[1] = (cfg_nrec >> 8) & 8'hFF; end
  endtask
  task automatic cfg_write(input [1:0] blk, input integer chan, input integer band,
                           input integer src, input integer addr,
                           input signed [34:0] w, input [2:0] ft, input det);
    reg [39:0] w40;
    begin
      w40 = {{5{w[34]}}, w};
      pbuf[plen]=8'd1; pbuf[plen+1]={6'd0,blk}; pbuf[plen+2]=chan[7:0];
      pbuf[plen+3]=band[7:0]; pbuf[plen+4]=src[7:0]; pbuf[plen+5]=addr[7:0];
      pbuf[plen+6]={5'd0,ft}; pbuf[plen+7]={7'd0,det};
      pbuf[plen+8]=w40[7:0]; pbuf[plen+9]=w40[15:8]; pbuf[plen+10]=w40[23:16];
      pbuf[plen+11]=w40[31:24]; pbuf[plen+12]=w40[39:32];
      plen = plen + 13; cfg_nrec = cfg_nrec + 1;
    end
  endtask
  task automatic cfg_commit(input [1:0] blk, input integer chan, input integer band);
    integer k;
    begin
      pbuf[plen]=8'd2; pbuf[plen+1]={6'd0,blk}; pbuf[plen+2]=chan[7:0]; pbuf[plen+3]=band[7:0];
      for (k = 4; k < 13; k = k + 1) pbuf[plen+k]=8'd0;
      plen = plen + 13; cfg_nrec = cfg_nrec + 1;
    end
  endtask

  task automatic load_route_identity;
    integer d, s;
    begin
      cfg_begin;
      for (d = 0; d < ND; d = d + 1)
        for (s = 0; s < NS; s = s + 1)
          cfg_write(2'd2, d, 0, s, 0, (d == s) ? 35'sd1073741824 : 35'sd0, 3'd0, 1'b0);
      cfg_commit(2'd2, 0, 0);
      cfg_end;
      send_pkt(8'd3, 8'd10, plen); expect_resp(8'd3, 8'd10, 8'd0);
    end
  endtask

  task automatic load_pattern(input integer n, input integer kind);
    integer f, c, v, idx;
    begin
      plen = 0;
      pbuf[0]=8'd0; pbuf[1]=8'd0; pbuf[2]=n[7:0]; pbuf[3]=(n>>8)&8'hFF;
      idx = 4;
      for (f = 0; f < n; f = f + 1)
        for (c = 0; c < NC; c = c + 1) begin
          v = stim_word(f, c);
          if (kind == 0 && f == 0 && c == 0) v = -8388608;
          pbuf[idx]=v[7:0]; pbuf[idx+1]=v[15:8]; pbuf[idx+2]=v[23:16];
          idx = idx + 3;
        end
      plen = idx;
      send_pkt(8'd4, 8'd11, plen); expect_resp(8'd4, 8'd11, 8'd0);
    end
  endtask

  task automatic do_run(input integer n, input [7:0] seq);
    begin
      pbuf[0]=n[7:0]; pbuf[1]=(n>>8)&8'hFF; plen=2;
      send_pkt(8'd5, seq, plen); expect_resp(8'd5, seq, 8'd0);
      if ((rbuf[1] | (rbuf[2]<<8)) != n) begin
        errors = errors + 1; $display("FAIL: RUN cap_count %0d exp %0d", rbuf[1]|(rbuf[2]<<8), n);
      end
    end
  endtask

  task automatic read_check_capture(input integer n, input integer kind);
    integer f, d, c, off, base, yy, gg, sf, ss;
    reg [23:0] u24;
    reg [31:0] u32;
    begin
      pbuf[0]=8'd0; pbuf[1]=8'd0; pbuf[2]=n[7:0]; pbuf[3]=(n>>8)&8'hFF; plen=4;
      send_pkt(8'd6, 8'd12, plen); expect_resp(8'd6, 8'd12, 8'd0);
      if (rlen != 5 + n*CAP_BYTES) begin
        errors = errors + 1; $display("FAIL: capture len %0d exp %0d", rlen, 5+n*CAP_BYTES);
      end
      for (f = 0; f < n; f = f + 1) begin
        base = 5 + f*CAP_BYTES;
        for (d = 0; d < ND; d = d + 1) begin
          off = base + 3*d;
          u24 = {rbuf[off+2], rbuf[off+1], rbuf[off]};
          yy = $signed(u24);
          if (kind == 0) begin
            if (yy != clamp24((f == 0 && d == 0) ? -8388608 : stim_word(f, d))) begin
              errors = errors + 1; $display("FAIL: identity y[%0d][%0d]=%0d exp %0d", f, d, yy, clamp24((f == 0 && d == 0) ? -8388608 : stim_word(f, d)));
            end
          end else begin
            if (yy != exp_y[f*ND+d]) begin
              errors = errors + 1; $display("FAIL: active y[%0d][%0d]=%0d exp %0d", f, d, yy, exp_y[f*ND+d]);
            end
          end
        end
        sf = rbuf[base + 3*ND];
        ss = rbuf[base + 3*ND + (ND+7)/8];
        if (kind == 0) begin
          if (sf != 0 || ss != 0) begin errors = errors + 1; $display("FAIL: identity flags f%0d", f); end
        end else begin
          if (sf != exp_f[f]) begin errors = errors + 1; $display("FAIL: active sat_flag f%0d=%0d exp %0d", f, sf, exp_f[f]); end
          if (ss != exp_s[f]) begin errors = errors + 1; $display("FAIL: active sat_strip f%0d=%0d exp %0d", f, ss, exp_s[f]); end
        end
        for (c = 0; c < NC; c = c + 1) begin
          off = base + 3*ND + (ND+7)/8 + (NC+7)/8 + 4*c;
          u32 = {rbuf[off+3], rbuf[off+2], rbuf[off+1], rbuf[off]};
          gg = $signed(u32);
          if (kind == 0) begin
            if (gg != 0) begin errors = errors + 1; $display("FAIL: identity gr f%0d c%0d", f, c); end
          end else begin
            if (gg != exp_gr[f*NC+c]) begin
              errors = errors + 1; $display("FAIL: active gr[%0d][%0d]=%0d exp %0d", f, c, gg, exp_gr[f*NC+c]);
            end
          end
        end
      end
    end
  endtask

  task automatic do_reset_cmd(input [7:0] seq);
    begin send_pkt(8'd2, seq, 0); expect_resp(8'd2, seq, 8'd0); repeat (40) @(negedge clk); end
  endtask

  task automatic do_status(input [7:0] seq);
    begin send_pkt(8'd7, seq, 0); expect_resp(8'd7, seq, 8'd0); end
  endtask

  initial begin
    repeat (20) @(negedge clk);
    rst_btn = 1'b0;
    repeat (32) @(negedge clk);
    checks_en = 1'b1;

    send_pkt(8'd1, 8'd1, 0); expect_resp(8'd1, 8'd1, 8'd0);
    if (rbuf[1] != 8'hB1 || rbuf[2] != 8'h01 || rbuf[3] != NC || rbuf[4] != NS ||
        rbuf[5] != ND || (rbuf[6] | (rbuf[7]<<8)) != DEPTH || rbuf[8] != 48) begin
      errors = errors + 1; $display("FAIL: PING geometry");
    end

    do_reset_cmd(8'd2);
    load_route_identity;
    load_pattern(NFR, 0);
    do_run(NFR, 8'd13);
    if (rbuf[3] != 0) begin errors = errors + 1; $display("FAIL: identity sat_sticky != 0"); end
    read_check_capture(NFR, 0);
    do_status(8'd14);
    if ((rbuf[2] | (rbuf[3]<<8)) != NFR || (rbuf[4] | (rbuf[5]<<8)) != NFR || rbuf[6] != 0) begin
      errors = errors + 1; $display("FAIL: STATUS after identity");
    end

    begin : bad_crc
      reg [7:0] c;
      uart_tx_byte(8'hB1); uart_tx_byte(8'd1); uart_tx_byte(8'd21);
      uart_tx_byte(8'd0); uart_tx_byte(8'd0);
      c = crc8_byte(8'h00, 8'd1); c = crc8_byte(c, 8'd21);
      c = crc8_byte(c, 8'd0); c = crc8_byte(c, 8'd0);
      uart_tx_byte(c ^ 8'hFF);
    end
    expect_resp(8'd1, 8'd21, 8'd1);
    do_status(8'd22);
    if ((rbuf[6] & 8'h01) == 0) begin errors = errors + 1; $display("FAIL: CRC sticky not set"); end

    begin : ferr_inject
      integer k;
      @(negedge clk); uart_rxd = 1'b0; repeat (DIV) @(negedge clk);
      for (k = 0; k < 8; k = k + 1) begin uart_rxd = 1'b1; repeat (DIV) @(negedge clk); end
      uart_rxd = 1'b0; repeat (DIV) @(negedge clk);
      uart_rxd = 1'b1; repeat (12 * DIV) @(negedge clk);
    end
    do_status(8'd23);
    if ((rbuf[6] & 8'h02) == 0) begin errors = errors + 1; $display("FAIL: framing sticky not set"); end

    do_reset_cmd(8'd3);
    do_status(8'd24);
    if (rbuf[6] != 0) begin errors = errors + 1; $display("FAIL: RESET did not clear sticky errors"); end
    begin : active_cfg
      integer c, b, a, d, s;
      cfg_begin;
      for (c = 0; c < NC; c = c + 1)
        for (b = 0; b < 5; b = b + 1) begin
          for (a = 0; a < 8; a = a + 1)
            cfg_write(2'd0, c, b, 0, a, eq_act[b*8+a], (b == 0) ? 3'd3 : 3'd0, 1'b0);
          cfg_commit(2'd0, c, b);
        end
      for (c = 0; c < NC; c = c + 1) begin
        for (a = 0; a < 8; a = a + 1) cfg_write(2'd1, c, 0, 0, a, cp_act[a], 3'd0, 1'b0);
        cfg_commit(2'd1, c, 0);
      end
      for (d = 0; d < ND; d = d + 1)
        for (s = 0; s < NS; s = s + 1)
          cfg_write(2'd2, d, 0, s, 0, $signed({3'b000, rt_act[d*NS+s]}), 3'd0, 1'b0);
      cfg_commit(2'd2, 0, 0);
      cfg_end;
      send_pkt(8'd3, 8'd30, plen); expect_resp(8'd3, 8'd30, 8'd0);
    end
    load_pattern(NFR, 1);
    do_run(NFR, 8'd31);
    if (rbuf[3] != 1) begin errors = errors + 1; $display("FAIL: active sat_sticky != 1"); end
    read_check_capture(NFR, 1);

    do_reset_cmd(8'd4);
    load_route_identity;
    sw = 1'b1; repeat (4) @(negedge clk);
    do_run(8, 8'd40);
    sw = 1'b0; repeat (4) @(negedge clk);

    rst_btn = 1'b1; repeat (20) @(negedge clk); rst_btn = 1'b0; repeat (32) @(negedge clk);
    do_status(8'd50);
    if ((rbuf[2] | (rbuf[3]<<8)) != 0 || (rbuf[4] | (rbuf[5]<<8)) != 0) begin
      errors = errors + 1; $display("FAIL: button reset did not clear counters");
    end

    if (errors == 0) $display("TB_GATE_B1_WRAPPER: PASS (0 errors)");
    else             $display("TB_GATE_B1_WRAPPER: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #50_000_000;
    $display("TB_GATE_B1_WRAPPER: FAIL (timeout)");
    $finish;
  end

endmodule
