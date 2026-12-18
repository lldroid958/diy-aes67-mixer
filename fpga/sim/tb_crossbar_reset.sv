// -----------------------------------------------------------------------------
// tb_crossbar_reset — 4-state Icarus Verilog reset/X-propagation test for
//                     tdm_crossbar_router.
//
// DUT0: 4x4, RAMP_SAMPLES=8 (hand-checkable golden vectors below, generated
//       from the FROZEN crossbar_bit_accurate structure; fpga/golden/ is NOT
//       modified). DUT1: pilot 32x32 geometry, RAMP_SAMPLES=8 (reset/X +
//       unity + atomic-commit structural checks; full 32x32 numeric coverage
//       is Tier-1 test_tier1_crossbar.py).
//
// Build/run (repo root; artifacts stay in build/, AGENTS.md §2.3):
//   iverilog -g2012 -o build/tb_crossbar_reset.vvp \
//       fpga/rtl/tdm_crossbar_router.sv fpga/sim/tb_crossbar_reset.sv
//   vvp build/tb_crossbar_reset.vvp    # prints "TB_CROSSBAR_RESET: PASS"
// Results: PENDING CI — not executed in the authoring environment (AGENTS §2.1).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_crossbar_reset;

  localparam integer NS0 = 4, ND0 = 4, RAMP0 = 8;
  localparam integer NS1 = 32, ND1 = 32, RAMP1 = 8;
  localparam integer U = 1073741824;              // 2^30 unity Q2.30

  logic clk = 1'b0;
  logic rst = 1'b1;

  // ---- DUT0 signals (4x4) ----------------------------------------------------
  logic [NS0*24-1:0] x_in = {NS0*24{1'bx}};
  logic x_valid = 1'bx;
  wire  x_ready;
  wire  [ND0*24-1:0] y_out;
  wire  [ND0-1:0] sat_flag;
  wire  y_valid;
  logic y_ready = 1'b0;
  logic hard_mute = 1'bx;
  logic route_we = 1'b0;
  logic [1:0] route_dst = {2{1'bx}};
  logic [1:0] route_src = {2{1'bx}};
  logic [31:0] route_wdata = {32{1'bx}};
  logic route_commit = 1'bx;

  // ---- DUT1 signals (32x32) --------------------------------------------------
  logic [NS1*24-1:0] x1_in = {NS1*24{1'bx}};
  logic x1_valid = 1'b0;
  wire  x1_ready;
  wire  [ND1*24-1:0] y1_out;
  wire  [ND1-1:0] sat1_flag;
  wire  y1_valid;
  logic y1_ready = 1'b1;
  logic hard1_mute = 1'b0;
  logic route1_we = 1'b0;
  logic [4:0] route1_dst = 5'd0;
  logic [4:0] route1_src = 5'd0;
  logic [31:0] route1_wdata = 32'd0;
  logic route1_commit = 1'b0;

  integer errors = 0;
  integer i, j, oc, oc1;

  tdm_crossbar_router #(.N_SRC(NS0), .N_DST(ND0), .RAMP_SAMPLES(RAMP0),
                        .SEQ_CYCLES_PER_MAC(1)) dut (
    .clk(clk), .rst(rst), .x_in(x_in), .x_valid(x_valid), .x_ready(x_ready),
    .y_out(y_out), .sat_flag(sat_flag), .y_valid(y_valid), .y_ready(y_ready),
    .hard_mute(hard_mute), .route_we(route_we), .route_dst(route_dst),
    .route_src(route_src), .route_wdata(route_wdata), .route_commit(route_commit));

  tdm_crossbar_router #(.N_SRC(NS1), .N_DST(ND1), .RAMP_SAMPLES(RAMP1),
                        .SEQ_CYCLES_PER_MAC(1)) dut1 (
    .clk(clk), .rst(rst), .x_in(x1_in), .x_valid(x1_valid), .x_ready(x1_ready),
    .y_out(y1_out), .sat_flag(sat1_flag), .y_valid(y1_valid), .y_ready(y1_ready),
    .hard_mute(hard1_mute), .route_we(route1_we), .route_dst(route1_dst),
    .route_src(route1_src), .route_wdata(route1_wdata), .route_commit(route1_commit));

  always #5 clk = ~clk;

  // ---- golden vectors (generated from crossbar_bit_accurate, frozen model) ---
  // Record B: 26 frames x 4 src, G1=identity load @0, G2 commit @10, RAMP=8.
  // G2: dst0<-src1, dst1<-src2, dst2 gain 0.5 on src2, dst3 untouched.
  reg signed [23:0] g_xB [0:103];
  reg signed [23:0] g_yB [0:103];
  // Record C: overdrive, dst0 = src0+src1 unity, 0.8 FS each -> sat every beat.
  reg signed [23:0] g_xC [0:31];
  reg signed [23:0] g_yC [0:31];
  // captured outputs
  reg signed [23:0] yq  [0:255];
  reg [ND0-1:0]     fq  [0:255];
  reg signed [23:0] y1q [0:831];
  reg [ND1-1:0]     f1q [0:255];

  initial begin
    g_xB[0]=24'sd-3115779; g_xB[1]=24'sd-6058; g_xB[2]=24'sd851430; g_xB[3]=24'sd-3953643;
    g_xB[4]=24'sd-2953410; g_xB[5]=24'sd3592094; g_xB[6]=24'sd-3603573; g_xB[7]=24'sd-3105681;
    g_xB[8]=24'sd3760852; g_xB[9]=24'sd1022434; g_xB[10]=24'sd-1098965; g_xB[11]=24'sd95546;
    g_xB[12]=24'sd1366026; g_xB[13]=24'sd-1884846; g_xB[14]=24'sd-3036944; g_xB[15]=24'sd2416251;
    g_xB[16]=24'sd1429088; g_xB[17]=24'sd103870; g_xB[18]=24'sd2656978; g_xB[19]=24'sd411673;
    g_xB[20]=24'sd4034196; g_xB[21]=24'sd-2478754; g_xB[22]=24'sd450723; g_xB[23]=24'sd-137366;
    g_xB[24]=24'sd-1230820; g_xB[25]=24'sd768357; g_xB[26]=24'sd-2220454; g_xB[27]=24'sd2535060;
    g_xB[28]=24'sd3081417; g_xB[29]=24'sd-3114190; g_xB[30]=24'sd-276210; g_xB[31]=24'sd-1869444;
    g_xB[32]=24'sd-3497068; g_xB[33]=24'sd3321422; g_xB[34]=24'sd-587633; g_xB[35]=24'sd-2955380;
    g_xB[36]=24'sd1454269; g_xB[37]=24'sd-2497993; g_xB[38]=24'sd3367448; g_xB[39]=24'sd-2372732;
    g_xB[40]=24'sd-3916853; g_xB[41]=24'sd-2510132; g_xB[42]=24'sd-1293961; g_xB[43]=24'sd-260817;
    g_xB[44]=24'sd3406902; g_xB[45]=24'sd1655585; g_xB[46]=24'sd-1347876; g_xB[47]=24'sd-4052728;
    g_xB[48]=24'sd-2853606; g_xB[49]=24'sd4164406; g_xB[50]=24'sd-337927; g_xB[51]=24'sd1602559;
    g_xB[52]=24'sd-3735715; g_xB[53]=24'sd-3908670; g_xB[54]=24'sd2901537; g_xB[55]=24'sd737207;
    g_xB[56]=24'sd-1604659; g_xB[57]=24'sd-1531956; g_xB[58]=24'sd-3445728; g_xB[59]=24'sd-2745846;
    g_xB[60]=24'sd-3988061; g_xB[61]=24'sd2844785; g_xB[62]=24'sd-282669; g_xB[63]=24'sd-3127249;
    g_xB[64]=24'sd2006948; g_xB[65]=24'sd-2553049; g_xB[66]=24'sd-3674879; g_xB[67]=24'sd825373;
    g_xB[68]=24'sd3319857; g_xB[69]=24'sd-3968286; g_xB[70]=24'sd2559666; g_xB[71]=24'sd-2599042;
    g_xB[72]=24'sd-3414990; g_xB[73]=24'sd-4043628; g_xB[74]=24'sd-1736651; g_xB[75]=24'sd1905151;
    g_xB[76]=24'sd-57219; g_xB[77]=24'sd2960507; g_xB[78]=24'sd-2372204; g_xB[79]=24'sd-1550359;
    g_xB[80]=24'sd-2028862; g_xB[81]=24'sd4012281; g_xB[82]=24'sd3699426; g_xB[83]=24'sd-1336421;
    g_xB[84]=24'sd-536858; g_xB[85]=24'sd-1557600; g_xB[86]=24'sd2067867; g_xB[87]=24'sd-3858650;
    g_xB[88]=24'sd-3628585; g_xB[89]=24'sd-804991; g_xB[90]=24'sd-2138306; g_xB[91]=24'sd2895957;
    g_xB[92]=24'sd2028425; g_xB[93]=24'sd384148; g_xB[94]=24'sd1354555; g_xB[95]=24'sd1612954;
    g_xB[96]=24'sd2357659; g_xB[97]=24'sd3586152; g_xB[98]=24'sd-2938234; g_xB[99]=24'sd1058056;
    g_xB[100]=24'sd-2989520; g_xB[101]=24'sd-477052; g_xB[102]=24'sd2401531; g_xB[103]=24'sd3310965;

    g_yB[0]=24'sd-3115779; g_yB[1]=24'sd-6058; g_yB[2]=24'sd851430; g_yB[3]=24'sd-3953643;
    g_yB[4]=24'sd-2953410; g_yB[5]=24'sd3592094; g_yB[6]=24'sd-3603573; g_yB[7]=24'sd-3105681;
    g_yB[8]=24'sd3760852; g_yB[9]=24'sd1022434; g_yB[10]=24'sd-1098965; g_yB[11]=24'sd95546;
    g_yB[12]=24'sd1366026; g_yB[13]=24'sd-1884846; g_yB[14]=24'sd-3036944; g_yB[15]=24'sd2416251;
    g_yB[16]=24'sd1429088; g_yB[17]=24'sd103870; g_yB[18]=24'sd2656978; g_yB[19]=24'sd411673;
    g_yB[20]=24'sd4034196; g_yB[21]=24'sd-2478754; g_yB[22]=24'sd450723; g_yB[23]=24'sd-137366;
    g_yB[24]=24'sd-1230820; g_yB[25]=24'sd768357; g_yB[26]=24'sd-2220454; g_yB[27]=24'sd2535060;
    g_yB[28]=24'sd3081417; g_yB[29]=24'sd-3114190; g_yB[30]=24'sd-276210; g_yB[31]=24'sd-1869444;
    g_yB[32]=24'sd-3497068; g_yB[33]=24'sd3321422; g_yB[34]=24'sd-587633; g_yB[35]=24'sd-2955380;
    g_yB[36]=24'sd1454269; g_yB[37]=24'sd-2497993; g_yB[38]=24'sd3367448; g_yB[39]=24'sd-2372732;
    g_yB[40]=24'sd-3741013; g_yB[41]=24'sd-2358111; g_yB[42]=24'sd-1213088; g_yB[43]=24'sd-260817;
    g_yB[44]=24'sd2969073; g_yB[45]=24'sd904720; g_yB[46]=24'sd-1179391; g_yB[47]=24'sd-4052728;
    g_yB[48]=24'sd-221851; g_yB[49]=24'sd2476031; g_yB[50]=24'sd-274566; g_yB[51]=24'sd1602559;
    g_yB[52]=24'sd-3822192; g_yB[53]=24'sd-503566; g_yB[54]=24'sd2176153; g_yB[55]=24'sd737207;
    g_yB[56]=24'sd-1559220; g_yB[57]=24'sd-2728063; g_yB[58]=24'sd-2368938; g_yB[59]=24'sd-2745846;
    g_yB[60]=24'sd1136574; g_yB[61]=24'sd499195; g_yB[62]=24'sd-176668; g_yB[63]=24'sd-3127249;
    g_yB[64]=24'sd-1983049; g_yB[65]=24'sd-3534650; g_yB[66]=24'sd-2067119; g_yB[67]=24'sd825373;
    g_yB[68]=24'sd-3968286; g_yB[69]=24'sd2559666; g_yB[70]=24'sd1279833; g_yB[71]=24'sd-2599042;
    g_yB[72]=24'sd-4043628; g_yB[73]=24'sd-1736651; g_yB[74]=24'sd-868325; g_yB[75]=24'sd1905151;
    g_yB[76]=24'sd2960507; g_yB[77]=24'sd-2372204; g_yB[78]=24'sd-1186102; g_yB[79]=24'sd-1550359;
    g_yB[80]=24'sd4012281; g_yB[81]=24'sd3699426; g_yB[82]=24'sd1849713; g_yB[83]=24'sd-1336421;
    g_yB[84]=24'sd-1557600; g_yB[85]=24'sd2067867; g_yB[86]=24'sd1033934; g_yB[87]=24'sd-3858650;
    g_yB[88]=24'sd-804991; g_yB[89]=24'sd-2138306; g_yB[90]=24'sd-1069153; g_yB[91]=24'sd2895957;
    g_yB[92]=24'sd384148; g_yB[93]=24'sd1354555; g_yB[94]=24'sd677278; g_yB[95]=24'sd1612954;
    g_yB[96]=24'sd3586152; g_yB[97]=24'sd-2938234; g_yB[98]=24'sd-1469117; g_yB[99]=24'sd1058056;
    g_yB[100]=24'sd-477052; g_yB[101]=24'sd2401531; g_yB[102]=24'sd1200766; g_yB[103]=24'sd3310965;

    for (i = 0; i < 8; i = i + 1) begin
      g_xC[4*i]=24'sd6710886; g_xC[4*i+1]=24'sd6710886;
      g_xC[4*i+2]=24'sd-6710886; g_xC[4*i+3]=24'sd0;
      g_yC[4*i]=24'sd8388607; g_yC[4*i+1]=24'sd6710886;
      g_yC[4*i+2]=24'sd-6710886; g_yC[4*i+3]=24'sd0;
    end
  end

`ifdef DUMP
  initial begin
    $dumpfile("build/tb_crossbar_reset.vcd");
    $dumpvars(0, tb_crossbar_reset);
  end
`endif

  // ---- output capture monitors ----------------------------------------------
  always @(posedge clk) begin
    if (!rst && y_valid && y_ready) begin
      for (j = 0; j < ND0; j = j + 1) yq[oc*ND0+j] = y_out[j*24 +: 24];
      fq[oc] = sat_flag; oc = oc + 1;
    end
    if (!rst && y1_valid && y1_ready) begin
      for (j = 0; j < ND1; j = j + 1) y1q[oc1*ND1+j] = y1_out[j*24 +: 24];
      f1q[oc1] = sat1_flag; oc1 = oc1 + 1;
    end
  end

  // ---- X / reset checks -------------------------------------------------------
  task automatic chk_known;
    begin
      if ((^{y_out, sat_flag, y_valid, x_ready, dut.state, dut.d, dut.s, dut.ccnt,
             dut.k, dut.loaded, dut.pend, dut.acc, dut.g_act[0][0], dut.g_act[3][3],
             dut.g_prev[0][0], dut.g_sh[3][3], dut.x_frame[0], dut.y_work[0]}) === 1'bx) begin
        errors = errors + 1; $display("FAIL: DUT0 X/Z propagation @%0t", $time);
      end
      if ((^{y1_out, sat1_flag, y1_valid, x1_ready, dut1.state, dut1.d, dut1.s,
             dut1.ccnt, dut1.k, dut1.loaded, dut1.pend, dut1.acc, dut1.g_act[0][0],
             dut1.g_act[31][31], dut1.g_prev[0][0], dut1.g_sh[31][31],
             dut1.x_frame[0], dut1.y_work[0]}) === 1'bx) begin
        errors = errors + 1; $display("FAIL: DUT1 X/Z propagation @%0t", $time);
      end
    end
  endtask

  task automatic chk_reset_cleared;
    integer dd, ss;
    begin
      if (dut.state !== 1'b0 || dut.d !== 2'd0 || dut.s !== 2'd0 || dut.ccnt !== 1'd0
          || dut.k !== 3'd0 || dut.loaded !== 1'b0 || dut.pend !== 1'b0
          || dut.acc !== 48'sd0 || y_out !== 96'sd0 || y_valid !== 1'b0
          || sat_flag !== 4'b0 || x_ready !== 1'b1) begin
        errors = errors + 1; $display("FAIL: DUT0 reset state @%0t", $time);
      end
      for (dd = 0; dd < ND0; dd = dd + 1) begin
        if (dut.y_work[dd] !== 24'sd0 || dut.sat_work[dd] !== 1'b0) begin
          errors = errors + 1; $display("FAIL: DUT0 y_work reset @%0t", $time);
        end
        for (ss = 0; ss < NS0; ss = ss + 1)
          if (dut.g_act[dd][ss] !== 32'd0 || dut.g_prev[dd][ss] !== 32'd0
              || dut.g_sh[dd][ss] !== 32'd0) begin
            errors = errors + 1; $display("FAIL: DUT0 table reset [%0d][%0d] @%0t", dd, ss, $time);
          end
      end
      for (ss = 0; ss < NS0; ss = ss + 1)
        if (dut.x_frame[ss] !== 24'sd0) begin
          errors = errors + 1; $display("FAIL: DUT0 x_frame reset @%0t", $time);
        end
      if (dut1.state !== 1'b0 || dut1.d !== 5'd0 || dut1.s !== 5'd0 || dut1.ccnt !== 1'd0
          || dut1.k !== 3'd0 || dut1.loaded !== 1'b0 || dut1.pend !== 1'b0
          || dut1.acc !== 48'sd0 || y1_out !== 768'sd0 || y1_valid !== 1'b0
          || sat1_flag !== 32'b0 || x1_ready !== 1'b1) begin
        errors = errors + 1; $display("FAIL: DUT1 reset state @%0t", $time);
      end
      for (dd = 0; dd < ND1; dd = dd + 1)
        for (ss = 0; ss < NS1; ss = ss + 1)
          if (dut1.g_act[dd][ss] !== 32'd0 || dut1.g_prev[dd][ss] !== 32'd0
              || dut1.g_sh[dd][ss] !== 32'd0) begin
            errors = errors + 1; $display("FAIL: DUT1 table reset [%0d][%0d] @%0t", dd, ss, $time);
          end
    end
  endtask

  // ---- DUT0 drivers -------------------------------------------------------------
  task automatic send(input logic [NS0*24-1:0] v);
    integer guard;
    begin
      @(negedge clk); x_valid = 1'b1; x_in = v; route_we = 1'b0; route_commit = 1'b0;
      #1; // let concurrent negedge drivers (e.g. y_ready) settle combinational x_ready
      guard = 0;
      while (x_ready !== 1'b1 && guard < 10000) begin
        @(negedge clk); #1; guard = guard + 1;
      end
      if (x_ready !== 1'b1) begin
        errors = errors + 1;
        $display("FAIL: send x_ready timeout @%0t (state=%0b yv=%0b yr=%0b)", $time, dut.state, y_valid, y_ready);
        $finish;
      end
      @(posedge clk);                  // acceptance edge
      @(negedge clk); x_valid = 1'b0;
    end
  endtask

  task automatic send_rec_a(input integer n);
    integer f, s;
    reg [NS0*24-1:0] w;
    begin
      for (f = 0; f < n; f = f + 1) begin
        w = 0;
        for (s = 0; s < NS0; s = s + 1)
          w[s*24 +: 24] = (f == 0 && s == 0) ? 24'sd8388607
                          : (((s*7919 + f*104729 + 12345) % 16777215) - 8388607);
        send(w);
      end
    end
  endtask

  task automatic wr(input integer dd, input integer ss, input logic [31:0] w);
    begin
      @(negedge clk); route_we = 1'b1; route_dst = dd[1:0]; route_src = ss[1:0];
      route_wdata = w; x_valid = 1'b0;
      @(negedge clk); route_we = 1'b0;
    end
  endtask

  task automatic commit;
    begin
      @(negedge clk); route_commit = 1'b1; x_valid = 1'b0;
      @(negedge clk); route_commit = 1'b0;
    end
  endtask

  task automatic load_identity;
    integer dd;
    begin
      for (dd = 0; dd < ND0; dd = dd + 1) wr(dd, dd, U);
      commit;                          // first load after reset: NO ramp
    end
  endtask

  task automatic wait_out(input integer n);
    integer guard;
    begin
      guard = 0;
      while (oc < n && guard < 400000) begin @(posedge clk); guard = guard + 1; end
      if (oc < n) begin errors = errors + 1; $display("FAIL: output timeout oc=%0d exp=%0d @%0t", oc, n, $time); end
    end
  endtask

  task automatic cmp_golden(input integer n);
    integer k;
    begin
      for (k = 0; k < n*ND0; k = k + 1)
        if (yq[k] !== g_yB[k]) begin
          errors = errors + 1; $display("FAIL: B y[%0d]=%0d exp=%0d @%0t", k, yq[k], g_yB[k], $time);
        end
      for (k = 0; k < n; k = k + 1)
        if (fq[k] !== 4'b0) begin errors = errors + 1; $display("FAIL: B sat[%0d] @%0t", k, $time); end
    end
  endtask

  task automatic do_reset;
    begin
      @(negedge clk); rst = 1'b1;
      @(posedge clk); #1; chk_reset_cleared;
      @(negedge clk); rst = 1'b0; x_valid = 1'b0; x_in = 96'sd0; y_ready = 1'b1;
      hard_mute = 1'b0; route_we = 1'b0; route_commit = 1'b0;
      route_dst = 2'd0; route_src = 2'd0; route_wdata = 32'd0;
      #1; chk_known;
      oc = 0;
    end
  endtask

  // ---- DUT1 drivers ---------------------------------------------------------------
  function automatic logic [23:0] x1_word(input integer f, input integer s);
    x1_word = ((s*100003 + f*7919) % 2000001) - 1000000;
  endfunction

  task automatic send1(input integer f);
    integer s, guard;
    reg [NS1*24-1:0] w;
    begin
      w = 0;
      for (s = 0; s < NS1; s = s + 1) w[s*24 +: 24] = x1_word(f, s);
      @(negedge clk); x1_valid = 1'b1; x1_in = w; route1_we = 1'b0; route1_commit = 1'b0;
      #1;
      guard = 0;
      while (x1_ready !== 1'b1 && guard < 10000) begin @(negedge clk); #1; guard = guard + 1; end
      if (x1_ready !== 1'b1) begin
        errors = errors + 1; $display("FAIL: DUT1 send timeout @%0t", $time); $finish;
      end
      @(posedge clk);
      @(negedge clk); x1_valid = 1'b0;
    end
  endtask

  task automatic wr1(input integer dd, input integer ss, input logic [31:0] w);
    begin
      @(negedge clk); route1_we = 1'b1; route1_dst = dd[4:0]; route1_src = ss[4:0];
      route1_wdata = w; x1_valid = 1'b0;
      @(negedge clk); route1_we = 1'b0;
    end
  endtask

  task automatic commit1;
    begin
      @(negedge clk); route1_commit = 1'b1; x1_valid = 1'b0;
      @(negedge clk); route1_commit = 1'b0;
    end
  endtask

  task automatic wait_out1(input integer n);
    integer guard;
    begin
      guard = 0;
      while (oc1 < n && guard < 800000) begin @(posedge clk); guard = guard + 1; end
      if (oc1 < n) begin errors = errors + 1; $display("FAIL: DUT1 output timeout oc1=%0d exp=%0d @%0t", oc1, n, $time); end
    end
  endtask

  // ---- main sequence -----------------------------------------------------------
  initial begin
    oc = 0; oc1 = 0;
    repeat (3) @(posedge clk);
    #1;
    chk_reset_cleared;                 // X inputs during reset must not leak
    chk_known;

    @(negedge clk);
    rst = 1'b0; x_valid = 1'b0; x_in = 96'sd0; y_ready = 1'b1; hard_mute = 1'b0;
    route_we = 1'b0; route_commit = 1'b0; route_dst = 2'd0; route_src = 2'd0; route_wdata = 32'd0;
    #1;
    if (x_ready !== 1'b1) begin errors = errors + 1; $display("FAIL: x_ready not 1 after reset @%0t", $time); end
    repeat (4) begin
      @(negedge clk); chk_known;
      if (y_valid !== 1'b0 || y1_valid !== 1'b0) begin
        errors = errors + 1; $display("FAIL: spurious y_valid @%0t", $time);
      end
    end

    // ---- record A: unity identity, reset load without ramp -------------------
    load_identity;
    send_rec_a(12);
    wait_out(12);
    for (i = 0; i < 12; i = i + 1) begin
      for (j = 0; j < NS0; j = j + 1) begin
        if (yq[i*ND0+j] !== (((j*7919 + i*104729 + 12345) % 16777215) - 8388607)
            && !(i == 0 && j == 0)) begin
          errors = errors + 1; $display("FAIL: A identity y[%0d][%0d] @%0t", i, j, $time);
        end
      end
      if (fq[i] !== 4'b0) begin errors = errors + 1; $display("FAIL: A sat[%0d] @%0t", i, $time); end
    end
    if (yq[0] !== 24'sd8388607) begin
      errors = errors + 1; $display("FAIL: latency != 1 sample (impulse beat0) @%0t", $time);
    end
    chk_known;

    // ---- hard_mute: emergency zero, deterministic resume ----------------------
    @(negedge clk); hard_mute = 1'b1;
    send_rec_a(1);                     // one muted frame (hm held through RUN)
    wait_out(13);
    if (yq[12*ND0] !== 24'sd0 || yq[12*ND0+1] !== 24'sd0 || fq[12] !== 4'b0) begin
      errors = errors + 1; $display("FAIL: hard_mute output not zero @%0t", $time);
    end
    @(negedge clk); hard_mute = 1'b0;
    chk_known;

    // ---- record B: atomic mid-record commit @10, RAMP=8 ------------------------
    do_reset;
    load_identity;
    for (i = 0; i < 10; i = i + 1) begin
      automatic logic [NS0*24-1:0] w = 0;
      for (j = 0; j < NS0; j = j + 1) w[j*24 +: 24] = g_xB[i*NS0+j];
      send(w);
    end
    wr(0, 0, 32'd0); wr(0, 1, U);      // G2: dst0 <- src1
    wr(1, 1, 32'd0); wr(1, 2, U);      //     dst1 <- src2
    wr(2, 2, U/2);                     //     dst2 gain 0.5 (dst3 untouched)
    commit;
    for (i = 10; i < 26; i = i + 1) begin
      automatic logic [NS0*24-1:0] w = 0;
      for (j = 0; j < NS0; j = j + 1) w[j*24 +: 24] = g_xB[i*NS0+j];
      send(w);
    end
    wait_out(26);
    cmp_golden(26);
    // atomicity: first change at beat 10 for dst0/1/2; dst3 NEVER changes
    for (j = 0; j < 3; j = j + 1) begin
      automatic integer fc = -1;
      for (i = 0; i < 26; i = i + 1)
        if (fc < 0 && yq[i*ND0+j] !== g_xB[i*NS0+j]) fc = i;
      if (fc != 10) begin
        errors = errors + 1; $display("FAIL: non-atomic dst%0d first-change=%0d @%0t", j, fc, $time);
      end
    end
    for (i = 0; i < 26; i = i + 1)
      if (yq[i*ND0+3] !== g_xB[i*NS0+3]) begin
        errors = errors + 1; $display("FAIL: untouched dst3 changed @%0t", $time);
      end
    chk_known;

    // ---- record C: overdrive saturation ----------------------------------------
    do_reset;
    wr(0, 0, U); wr(0, 1, U); wr(1, 1, U); wr(2, 2, U); wr(3, 3, U);
    commit;
    for (i = 0; i < 8; i = i + 1) begin
      automatic logic [NS0*24-1:0] w = 0;
      for (j = 0; j < NS0; j = j + 1) w[j*24 +: 24] = g_xC[i*NS0+j];
      send(w);
    end
    wait_out(8);
    for (i = 0; i < 8*ND0; i = i + 1)
      if (yq[i] !== g_yC[i]) begin
        errors = errors + 1; $display("FAIL: C y[%0d]=%0d exp=%0d @%0t", i, yq[i], g_yC[i], $time);
      end
    for (i = 0; i < 8; i = i + 1)
      if (fq[i] !== 4'b0001) begin
        errors = errors + 1; $display("FAIL: C sat[%0d]=%b exp=0001 @%0t", i, fq[i], $time);
      end
    chk_known;

    // ---- backpressure: fork/join stalls (settle #1, force y_ready before join) --
    do_reset;
    load_identity;
    oc = 0;
    fork
      begin
        send_rec_a(12);
      end
      begin
        repeat (600) begin
          @(negedge clk);
          y_ready = (($random % 3) != 0);
          #1;
          chk_known;
        end
        @(negedge clk);
        y_ready = 1'b1;                // force ready at end of stall branch before join
        #1;
      end
    join
    y_ready = 1'b1;
    wait_out(12);
    for (i = 0; i < 12; i = i + 1)
      for (j = 0; j < NS0; j = j + 1)
        if (yq[i*ND0+j] !== (((j*7919 + i*104729 + 12345) % 16777215) - 8388607)
            && !(i == 0 && j == 0)) begin
          errors = errors + 1; $display("FAIL: stall identity y[%0d][%0d] @%0t", i, j, $time);
        end
    chk_known;

    // ---- mid-stream synchronous reset (must NOT act asynchronously) ------------
    oc = 0;
    send_rec_a(4);
    @(negedge clk);
    begin : mid_reset
      reg [31:0] cap;
      cap = dut.g_act[0][0];
      rst = 1'b1;
      #1;
      if (dut.g_act[0][0] !== cap) begin
        errors = errors + 1; $display("FAIL: reset acted asynchronously @%0t", $time);
      end
      @(posedge clk); #1;
      chk_reset_cleared;
      @(negedge clk); rst = 1'b0; y_ready = 1'b1;
    end
    oc = 0;
    load_identity;
    send_rec_a(12);
    wait_out(12);
    for (i = 0; i < 12; i = i + 1)
      for (j = 0; j < NS0; j = j + 1)
        if (yq[i*ND0+j] !== (((j*7919 + i*104729 + 12345) % 16777215) - 8388607)
            && !(i == 0 && j == 0)) begin
          errors = errors + 1; $display("FAIL: post-reset identity y[%0d][%0d] @%0t", i, j, $time);
        end
    chk_known;

    // ---- reset aborts a pending (stalled) output --------------------------------
    oc = 0;
    send_rec_a(1);
    begin : abort_wait
      integer guard; guard = 0;
      while (y_valid !== 1'b1 && guard < 2000) begin @(negedge clk); guard = guard + 1; end
    end
    @(negedge clk); y_ready = 1'b0; #1;
    if (y_valid !== 1'b1) begin errors = errors + 1; $display("FAIL: expected pending output @%0t", $time); end
    if (x_ready !== 1'b0) begin errors = errors + 1; $display("FAIL: backpressure missing @%0t", $time); end
    rst = 1'b1;
    @(posedge clk); #1;
    chk_reset_cleared;
    @(negedge clk); rst = 1'b0; y_ready = 1'b1;
    @(negedge clk); chk_known;

    // ---- DUT1 (32x32): unity + atomic commit structural checks ------------------
    oc1 = 0;
    for (i = 0; i < NS1; i = i + 1) wr1(i, i, U);
    commit1;
    for (i = 0; i < 10; i = i + 1) send1(i);
    wr1(0, 0, 32'd0); wr1(0, 1, U);
    wr1(31, 31, 32'd0); wr1(31, 30, U);
    commit1;                           // commit @ frame 10 (>= RAMP1 spacing)
    for (i = 10; i < 26; i = i + 1) send1(i);
    wait_out1(26);
    for (i = 0; i < 26; i = i + 1) begin
      if (f1q[i] !== 32'b0) begin errors = errors + 1; $display("FAIL: DUT1 sat[%0d] @%0t", i, $time); end
      for (j = 1; j < 31; j = j + 1)
        if (y1q[i*ND1+j] !== x1_word(i, j)) begin
          errors = errors + 1; $display("FAIL: DUT1 untouched dst%0d beat%0d @%0t", j, i, $time);
        end
      if (i < 10) begin
        if (y1q[i*ND1] !== x1_word(i, 0) || y1q[i*ND1+31] !== x1_word(i, 31)) begin
          errors = errors + 1; $display("FAIL: DUT1 pre-commit beat%0d @%0t", i, $time);
        end
      end
    end
    begin : dut1_atomic
      integer fc0, fc31;
      fc0 = -1; fc31 = -1;
      for (i = 0; i < 26; i = i + 1) begin
        if (fc0 < 0 && y1q[i*ND1] !== x1_word(i, 0)) fc0 = i;
        if (fc31 < 0 && y1q[i*ND1+31] !== x1_word(i, 31)) fc31 = i;
      end
      if (fc0 != 10 || fc31 != 10) begin
        errors = errors + 1;
        $display("FAIL: DUT1 non-atomic commit fc0=%0d fc31=%0d @%0t", fc0, fc31, $time);
      end
    end
    // endpoint EXACT at beat c+RAMP-1 = 17 and held afterwards
    for (i = 17; i < 26; i = i + 1)
      if (y1q[i*ND1] !== x1_word(i, 1) || y1q[i*ND1+31] !== x1_word(i, 30)) begin
        errors = errors + 1; $display("FAIL: DUT1 endpoint beat%0d @%0t", i, $time);
      end
    chk_known;

    if (errors == 0) $display("TB_CROSSBAR_RESET: PASS (0 errors)");
    else             $display("TB_CROSSBAR_RESET: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #20000000;
    $display("TB_CROSSBAR_RESET: FAIL (timeout)");
    $finish;
  end

endmodule
