// -----------------------------------------------------------------------------
// tb_m3a_reset — 4-state Icarus Verilog reset / X-propagation test for m3a_pilot_top.
//
// DUT0: NUM_CHANNELS=4, N_SRC=4, N_DST=4, RAMP_SAMPLES=8 (hand-checkable golden
//       vectors below; unity strips => top output == frozen crossbar output).
// DUT1: NUM_CHANNELS=8, N_SRC=8, N_DST=8, RAMP_SAMPLES=8 (multi-channel generate
//       reset/X + unity + atomic-commit structural checks). 32-strip elaboration
//       is covered by the Verilator 32x32 Tier-1 case and Vivado synthesis.
//
// Unity strips: the all-zero EQ packet (bell) and all-zero COMP packet are bit-exact
// unity (frozen module headers), so records A/B/C reuse the frozen crossbar golden
// vectors verbatim. An extra record loads the 0 dB bell EQ packet + ratio=1 COMP
// packet (generated from the frozen quantizers) and re-verifies unity through the
// config write/commit path. fpga/golden/ and the module RTLs are NOT modified.
//
// Build/run (repo root; artifacts stay in build/, AGENTS Sec.2.3):
//   python3 fpga/sim/gen_comp_luts.py
//   iverilog -g2012 -I fpga/rtl -o build/tb_m3a_reset.vvp \
//       fpga/rtl/biquad_cascade_5band.sv fpga/rtl/compressor_core.sv \
//       fpga/rtl/tdm_crossbar_router.sv fpga/rtl/m3a_pilot_top.sv \
//       fpga/sim/tb_m3a_reset.sv
//   vvp build/tb_m3a_reset.vvp    # prints "TB_M3A_RESET: PASS"
// Results: PENDING CI — not executed in the authoring environment (AGENTS Sec.2.1).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_m3a_reset;

  localparam integer NC0 = 4, NS0 = 4, ND0 = 4, RAMP0 = 8;
  localparam integer NC1 = 8, NS1 = 8, ND1 = 8, RAMP1 = 8;
  localparam integer U = 1073741824;              // 2^30 unity Q2.30

  logic clk = 1'b0;
  logic rst = 1'b1;
  always #5 clk = ~clk;

  // ---- DUT0 signals (4ch / 4x4) ----
  logic [NC0*24-1:0] x_in = {NC0*24{1'bx}};
  logic x_valid = 1'bx;
  wire  x_ready;
  wire  [ND0*24-1:0] y_out;
  wire  y_valid;
  logic y_ready = 1'b0;
  wire  [ND0-1:0] sat_flag;
  wire  [NC0-1:0] sat_strip;
  wire  sat_any;
  wire  sat_sticky;
  logic sat_clear = 1'b0;
  wire  [NC0*25-1:0] gr_meter;
  logic hard_mute = 1'bx;
  logic [NC0-1:0] bypass_eq = {NC0{1'bx}};
  logic [NC0*5-1:0] bypass_band = {NC0*5{1'bx}};
  logic [NC0-1:0] bypass_comp = {NC0{1'bx}};
  logic cfg_we = 1'b0;
  logic [1:0] cfg_block = 2'd0;
  logic [1:0] cfg_chan = 2'd0;
  logic [2:0] cfg_band = 3'd0;
  logic [1:0] cfg_src = 2'd0;
  logic [2:0] cfg_addr = 3'd0;
  logic signed [34:0] cfg_wdata = 35'sd0;
  logic [2:0] cfg_ftype = 3'd0;
  logic cfg_det = 1'b0;
  logic cfg_commit = 1'bx;

  m3a_pilot_top #(.NUM_CHANNELS(NC0), .N_SRC(NS0), .N_DST(ND0), .RAMP_SAMPLES(RAMP0),
                  .SEQ_CYCLES_PER_BAND(1), .SEQ_CYCLES_PER_MAC(1)) dut (
    .clk(clk), .rst(rst), .x_in(x_in), .x_valid(x_valid), .x_ready(x_ready),
    .y_out(y_out), .y_valid(y_valid), .y_ready(y_ready),
    .sat_flag(sat_flag), .sat_strip(sat_strip), .sat_any(sat_any),
    .sat_sticky(sat_sticky), .sat_clear(sat_clear), .gr_meter(gr_meter),
    .hard_mute(hard_mute), .bypass_eq(bypass_eq), .bypass_band(bypass_band),
    .bypass_comp(bypass_comp), .cfg_we(cfg_we), .cfg_block(cfg_block),
    .cfg_chan(cfg_chan), .cfg_band(cfg_band), .cfg_src(cfg_src), .cfg_addr(cfg_addr),
    .cfg_wdata(cfg_wdata), .cfg_ftype(cfg_ftype), .cfg_det(cfg_det), .cfg_commit(cfg_commit));

  // ---- DUT1 signals (8ch / 8x8) ----
  logic [NC1*24-1:0] x1_in = {NC1*24{1'bx}};
  logic x1_valid = 1'b0;
  wire  x1_ready;
  wire  [ND1*24-1:0] y1_out;
  wire  y1_valid;
  logic y1_ready = 1'b1;
  wire  [ND1-1:0] sat1_flag;
  wire  [NC1-1:0] sat1_strip;
  wire  sat1_any, sat1_sticky;
  logic sat1_clear = 1'b0;
  wire  [NC1*25-1:0] gr1_meter;
  logic hard1_mute = 1'b0;
  logic [NC1-1:0] bypass1_eq = {NC1{1'b0}};
  logic [NC1*5-1:0] bypass1_band = {NC1*5{1'b0}};
  logic [NC1-1:0] bypass1_comp = {NC1{1'b0}};
  logic cfg1_we = 1'b0;
  logic [1:0] cfg1_block = 2'd0;
  logic [2:0] cfg1_chan = 3'd0;
  logic [2:0] cfg1_band = 3'd0;
  logic [2:0] cfg1_src = 3'd0;
  logic [2:0] cfg1_addr = 3'd0;
  logic signed [34:0] cfg1_wdata = 35'sd0;
  logic [2:0] cfg1_ftype = 3'd0;
  logic cfg1_det = 1'b0;
  logic cfg1_commit = 1'b0;

  m3a_pilot_top #(.NUM_CHANNELS(NC1), .N_SRC(NS1), .N_DST(ND1), .RAMP_SAMPLES(RAMP1),
                  .SEQ_CYCLES_PER_BAND(1), .SEQ_CYCLES_PER_MAC(1)) dut1 (
    .clk(clk), .rst(rst), .x_in(x1_in), .x_valid(x1_valid), .x_ready(x1_ready),
    .y_out(y1_out), .y_valid(y1_valid), .y_ready(y1_ready),
    .sat_flag(sat1_flag), .sat_strip(sat1_strip), .sat_any(sat1_any),
    .sat_sticky(sat1_sticky), .sat_clear(sat1_clear), .gr_meter(gr1_meter),
    .hard_mute(hard1_mute), .bypass_eq(bypass1_eq), .bypass_band(bypass1_band),
    .bypass_comp(bypass1_comp), .cfg_we(cfg1_we), .cfg_block(cfg1_block),
    .cfg_chan(cfg1_chan), .cfg_band(cfg1_band), .cfg_src(cfg1_src), .cfg_addr(cfg1_addr),
    .cfg_wdata(cfg1_wdata), .cfg_ftype(cfg1_ftype), .cfg_det(cfg1_det), .cfg_commit(cfg1_commit));

  integer errors = 0;
  integer i, j, oc, oc1, fc;
  reg [NC0*24-1:0] w_tmp;

  // ---- frozen-oracle golden vectors (unity strips => crossbar records) ----
  reg signed [23:0] g_xB [0:103];
  reg signed [23:0] g_yB [0:103];
  reg signed [23:0] g_xC [0:31];
  reg signed [23:0] g_yC [0:31];
  reg signed [34:0] eq_u [0:7];
  reg signed [34:0] cp_u [0:7];
  reg signed [23:0] yq  [0:255];
  reg [ND0-1:0]     fq  [0:255];
  reg [NC0-1:0]     sq  [0:255];
  reg signed [23:0] y1q [0:255];
  reg [ND1-1:0]     f1q [0:255];

  initial begin
    g_xB[0]=-24'sd3115779; g_xB[1]=-24'sd6058; g_xB[2]=24'sd851430; g_xB[3]=-24'sd3953643;
    g_xB[4]=-24'sd2953410; g_xB[5]=24'sd3592094; g_xB[6]=-24'sd3603573; g_xB[7]=-24'sd3105681;
    g_xB[8]=24'sd3760852; g_xB[9]=24'sd1022434; g_xB[10]=-24'sd1098965; g_xB[11]=24'sd95546;
    g_xB[12]=24'sd1366026; g_xB[13]=-24'sd1884846; g_xB[14]=-24'sd3036944; g_xB[15]=24'sd2416251;
    g_xB[16]=24'sd1429088; g_xB[17]=24'sd103870; g_xB[18]=24'sd2656978; g_xB[19]=24'sd411673;
    g_xB[20]=24'sd4034196; g_xB[21]=-24'sd2478754; g_xB[22]=24'sd450723; g_xB[23]=-24'sd137366;
    g_xB[24]=-24'sd1230820; g_xB[25]=24'sd768357; g_xB[26]=-24'sd2220454; g_xB[27]=24'sd2535060;
    g_xB[28]=24'sd3081417; g_xB[29]=-24'sd3114190; g_xB[30]=-24'sd276210; g_xB[31]=-24'sd1869444;
    g_xB[32]=-24'sd3497068; g_xB[33]=24'sd3321422; g_xB[34]=-24'sd587633; g_xB[35]=-24'sd2955380;
    g_xB[36]=24'sd1454269; g_xB[37]=-24'sd2497993; g_xB[38]=24'sd3367448; g_xB[39]=-24'sd2372732;
    g_xB[40]=-24'sd3916853; g_xB[41]=-24'sd2510132; g_xB[42]=-24'sd1293961; g_xB[43]=-24'sd260817;
    g_xB[44]=24'sd3406902; g_xB[45]=24'sd1655585; g_xB[46]=-24'sd1347876; g_xB[47]=-24'sd4052728;
    g_xB[48]=-24'sd2853606; g_xB[49]=24'sd4164406; g_xB[50]=-24'sd337927; g_xB[51]=24'sd1602559;
    g_xB[52]=-24'sd3735715; g_xB[53]=-24'sd3908670; g_xB[54]=24'sd2901537; g_xB[55]=24'sd737207;
    g_xB[56]=-24'sd1604659; g_xB[57]=-24'sd1531956; g_xB[58]=-24'sd3445728; g_xB[59]=-24'sd2745846;
    g_xB[60]=-24'sd3988061; g_xB[61]=24'sd2844785; g_xB[62]=-24'sd282669; g_xB[63]=-24'sd3127249;
    g_xB[64]=24'sd2006948; g_xB[65]=-24'sd2553049; g_xB[66]=-24'sd3674879; g_xB[67]=24'sd825373;
    g_xB[68]=24'sd3319857; g_xB[69]=-24'sd3968286; g_xB[70]=24'sd2559666; g_xB[71]=-24'sd2599042;
    g_xB[72]=-24'sd3414990; g_xB[73]=-24'sd4043628; g_xB[74]=-24'sd1736651; g_xB[75]=24'sd1905151;
    g_xB[76]=-24'sd57219; g_xB[77]=24'sd2960507; g_xB[78]=24'sd2372204; g_xB[79]=-24'sd1550359;
    g_xB[80]=-24'sd2028862; g_xB[81]=24'sd4012281; g_xB[82]=24'sd3699426; g_xB[83]=-24'sd1336421;
    g_xB[84]=-24'sd536858; g_xB[85]=-24'sd1557600; g_xB[86]=24'sd2067867; g_xB[87]=-24'sd3858650;
    g_xB[88]=-24'sd3628585; g_xB[89]=-24'sd804991; g_xB[90]=-24'sd2138306; g_xB[91]=24'sd2895957;
    g_xB[92]=24'sd2028425; g_xB[93]=24'sd384148; g_xB[94]=24'sd1354555; g_xB[95]=24'sd1612954;
    g_xB[96]=24'sd2357659; g_xB[97]=24'sd3586152; g_xB[98]=-24'sd2938234; g_xB[99]=24'sd1058056;
    g_xB[100]=-24'sd2989520; g_xB[101]=-24'sd477052; g_xB[102]=24'sd2401531; g_xB[103]=24'sd3310965;

    g_yB[0]=-24'sd3115779; g_yB[1]=-24'sd6058; g_yB[2]=24'sd851430; g_yB[3]=-24'sd3953643;
    g_yB[4]=-24'sd2953410; g_yB[5]=24'sd3592094; g_yB[6]=-24'sd3603573; g_yB[7]=-24'sd3105681;
    g_yB[8]=24'sd3760852; g_yB[9]=24'sd1022434; g_yB[10]=-24'sd1098965; g_yB[11]=24'sd95546;
    g_yB[12]=24'sd1366026; g_yB[13]=-24'sd1884846; g_yB[14]=-24'sd3036944; g_yB[15]=24'sd2416251;
    g_yB[16]=24'sd1429088; g_yB[17]=24'sd103870; g_yB[18]=24'sd2656978; g_yB[19]=24'sd411673;
    g_yB[20]=24'sd4034196; g_yB[21]=-24'sd2478754; g_yB[22]=24'sd450723; g_yB[23]=-24'sd137366;
    g_yB[24]=-24'sd1230820; g_yB[25]=24'sd768357; g_yB[26]=-24'sd2220454; g_yB[27]=24'sd2535060;
    g_yB[28]=24'sd3081417; g_yB[29]=-24'sd3114190; g_yB[30]=-24'sd276210; g_yB[31]=-24'sd1869444;
    g_yB[32]=-24'sd3497068; g_yB[33]=24'sd3321422; g_yB[34]=-24'sd587633; g_yB[35]=-24'sd2955380;
    g_yB[36]=24'sd1454269; g_yB[37]=-24'sd2497993; g_yB[38]=24'sd3367448; g_yB[39]=-24'sd2372732;
    g_yB[40]=-24'sd3741013; g_yB[41]=-24'sd2358111; g_yB[42]=-24'sd1213088; g_yB[43]=-24'sd260817;
    g_yB[44]=24'sd2969073; g_yB[45]=24'sd904720; g_yB[46]=-24'sd1179391; g_yB[47]=-24'sd4052728;
    g_yB[48]=-24'sd221851; g_yB[49]=24'sd2476031; g_yB[50]=-24'sd274566; g_yB[51]=24'sd1602559;
    g_yB[52]=-24'sd3822192; g_yB[53]=-24'sd503566; g_yB[54]=24'sd2176153; g_yB[55]=24'sd737207;
    g_yB[56]=-24'sd1559220; g_yB[57]=-24'sd2728063; g_yB[58]=-24'sd2368938; g_yB[59]=-24'sd2745846;
    g_yB[60]=24'sd1136574; g_yB[61]=24'sd499195; g_yB[62]=-24'sd176668; g_yB[63]=-24'sd3127249;
    g_yB[64]=-24'sd1983049; g_yB[65]=-24'sd3534650; g_yB[66]=-24'sd2067119; g_yB[67]=24'sd825373;
    g_yB[68]=-24'sd3968286; g_yB[69]=24'sd2559666; g_yB[70]=24'sd1279833; g_yB[71]=-24'sd2599042;
    g_yB[72]=-24'sd4043628; g_yB[73]=-24'sd1736651; g_yB[74]=-24'sd868325; g_yB[75]=24'sd1905151;
    g_yB[76]=24'sd2960507; g_yB[77]=-24'sd2372204; g_yB[78]=-24'sd1186102; g_yB[79]=-24'sd1550359;
    g_yB[80]=24'sd4012281; g_yB[81]=24'sd3699426; g_yB[82]=24'sd1849713; g_yB[83]=-24'sd1336421;
    g_yB[84]=-24'sd1557600; g_yB[85]=24'sd2067867; g_yB[86]=24'sd1033934; g_yB[87]=-24'sd3858650;
    g_yB[88]=-24'sd804991; g_yB[89]=-24'sd2138306; g_yB[90]=-24'sd1069153; g_yB[91]=24'sd2895957;
    g_yB[92]=24'sd384148; g_yB[93]=24'sd677278; g_yB[94]=24'sd677278; g_yB[95]=24'sd1612954;
    g_yB[96]=24'sd3586152; g_yB[97]=-24'sd2938234; g_yB[98]=-24'sd1469117; g_yB[99]=24'sd1058056;
    g_yB[100]=-24'sd477052; g_yB[101]=24'sd2401531; g_yB[102]=24'sd1200766; g_yB[103]=24'sd3310965;

    for (i = 0; i < 8; i = i + 1) begin
      g_xC[4*i]=24'sd6710886; g_xC[4*i+1]=24'sd6710886;
      g_xC[4*i+2]=-24'sd6710886; g_xC[4*i+3]=24'sd0;
      g_yC[4*i]=24'sd8388607; g_yC[4*i+1]=24'sd6710886;
      g_yC[4*i+2]=-24'sd6710886; g_yC[4*i+3]=24'sd0;
    end

    // 0 dB bell EQ unity packet (Q2.33) + ratio=1 COMP unity packet, from frozen quantizers
    eq_u[0]=35'sd8282906490; eq_u[1]=35'sd542890374; eq_u[2]=35'sd140753515;
    eq_u[3]=35'sd268435456; eq_u[4]=35'sd0; eq_u[5]=35'sd0; eq_u[6]=35'sd0;
    eq_u[7]=35'sd536870912;
    cp_u[0]=-35'sd655360; cp_u[1]=35'sd0; cp_u[2]=35'sd0; cp_u[3]=35'sd0;
    cp_u[4]=35'sd4469267; cp_u[5]=35'sd447346; cp_u[6]=35'sd4469267; cp_u[7]=35'sd0;
  end

`ifdef DUMP
  initial begin
    $dumpfile("build/tb_m3a_reset.vcd");
    $dumpvars(0, tb_m3a_reset);
  end
`endif

  // ---- output capture monitors ----
  always @(posedge clk) begin
    if (!rst && y_valid && y_ready) begin
      for (j = 0; j < ND0; j = j + 1) yq[oc*ND0+j] = y_out[j*24 +: 24];
      fq[oc] = sat_flag; sq[oc] = sat_strip; oc = oc + 1;
    end
    if (!rst && y1_valid && y1_ready) begin
      for (j = 0; j < ND1; j = j + 1) y1q[oc1*ND1+j] = y1_out[j*24 +: 24];
      f1q[oc1] = sat1_flag; oc1 = oc1 + 1;
    end
  end

  // ---- X / reset checks ----
  wire logic               strip_eq_busy   [0:NC0-1];
  wire logic               strip_eq_yv     [0:NC0-1];
  wire logic               strip_comp_yv   [0:NC0-1];
  wire logic signed [24:0] strip_comp_gr   [0:NC0-1];
  wire logic signed [47:0] strip_comp_prms [0:NC0-1];
  wire logic               strip_comp_pend [0:NC0-1];
  wire logic signed [47:0] strip_eq_s1     [0:NC0-1][0:4];
  wire logic signed [47:0] strip_eq_s2     [0:NC0-1][0:4];
  wire logic               strip_eq_pend   [0:NC0-1][0:4];

  for (genvar gc = 0; gc < NC0; gc++) begin : g_chk_strip
    assign strip_eq_busy[gc]   = dut.g_strip[gc].u_eq.busy;
    assign strip_eq_yv[gc]     = dut.g_strip[gc].u_eq.y_valid;
    assign strip_comp_yv[gc]   = dut.g_strip[gc].u_comp.y_valid;
    assign strip_comp_gr[gc]   = dut.g_strip[gc].u_comp.gr_env;
    assign strip_comp_prms[gc] = dut.g_strip[gc].u_comp.p_rms;
    assign strip_comp_pend[gc] = dut.g_strip[gc].u_comp.pend;
    for (genvar gb = 0; gb < 5; gb++) begin : g_chk_band
      assign strip_eq_s1[gc][gb]   = dut.g_strip[gc].u_eq.s1_mem[0][gb];
      assign strip_eq_s2[gc][gb]   = dut.g_strip[gc].u_eq.s2_mem[0][gb];
      assign strip_eq_pend[gc][gb] = dut.g_strip[gc].u_eq.pend[0][gb];
    end
  end

  task automatic chk_known;
    begin
      if ((^{y_out, sat_flag, sat_strip, sat_any, sat_sticky, gr_meter, y_valid, x_ready,
             dut.hold_valid, dut.hold_frame, dut.hold_sat, dut.hold_gr,
             dut.sat_stage, dut.gr_stage, dut.in_count, dut.xb_count,
             dut.rt_pend, dut.rt_target, dut.route_commit_r,
             dut.cp_pend, dut.cp_chan_d, dut.cp_commit_r, dut.eq_sat_d, dut.byp_comp_d,
             dut.g_strip[0].u_eq.busy, dut.g_strip[0].u_eq.y_valid,
             dut.g_strip[0].u_eq.s1_mem[0][0], dut.g_strip[0].u_eq.pend[0][0],
             dut.g_strip[0].u_comp.gr_env, dut.g_strip[0].u_comp.p_rms,
             dut.g_strip[0].u_comp.y_valid, dut.g_strip[0].u_comp.pend,
             dut.u_xb.state, dut.u_xb.g_act[0][0], dut.u_xb.g_sh[3][3],
             dut.u_xb.k, dut.u_xb.loaded, dut.u_xb.pend, dut.u_xb.acc,
             dut.u_xb.x_frame[0]}) === 1'bx) begin
        errors = errors + 1; $display("FAIL: DUT0 X/Z propagation @%0t", $time);
      end
      if ((^{y1_out, sat1_flag, sat1_strip, sat1_any, sat1_sticky, gr1_meter, y1_valid, x1_ready,
             dut1.hold_valid, dut1.hold_frame, dut1.sat_stage, dut1.gr_stage,
             dut1.in_count, dut1.xb_count, dut1.rt_pend, dut1.cp_pend,
             dut1.g_strip[0].u_eq.busy, dut1.g_strip[7].u_eq.busy,
             dut1.g_strip[0].u_comp.gr_env, dut1.g_strip[7].u_comp.gr_env,
             dut1.u_xb.state, dut1.u_xb.g_act[0][0], dut1.u_xb.g_sh[7][7],
             dut1.u_xb.k, dut1.u_xb.loaded, dut1.u_xb.pend}) === 1'bx) begin
        errors = errors + 1; $display("FAIL: DUT1 X/Z propagation @%0t", $time);
      end
    end
  endtask

  task automatic chk_reset_cleared;
    integer c, b, dd, ss;
    begin
      if (dut.hold_valid !== 1'b0 || dut.hold_frame !== 96'sd0 || dut.hold_sat !== 4'sd0
          || dut.hold_gr !== 100'sd0 || dut.sat_stage !== 4'sd0 || dut.gr_stage !== 100'sd0
          || dut.in_count !== 32'd0 || dut.xb_count !== 32'd0 || dut.rt_pend !== 1'b0
          || dut.rt_target !== 32'd0 || dut.route_commit_r !== 1'b0 || dut.cp_pend !== 1'b0
          || dut.cp_chan_d !== 2'd0 || dut.cp_commit_r !== 1'b0 || dut.eq_sat_d !== 4'sd0
          || dut.byp_comp_d !== 4'sd0 || dut.sat_sticky !== 1'b0
          || y_out !== 96'sd0 || y_valid !== 1'b0 || sat_flag !== 4'b0
          || sat_strip !== 4'b0 || gr_meter !== 100'sd0 || x_ready !== 1'b1) begin
        errors = errors + 1; $display("FAIL: DUT0 top reset state @%0t", $time);
      end
      for (c = 0; c < NC0; c = c + 1) begin
        if (strip_eq_busy[c] !== 1'b0 || strip_eq_yv[c] !== 1'b0
            || strip_comp_yv[c] !== 1'b0 || strip_comp_gr[c] !== 25'sd0
            || strip_comp_prms[c] !== 48'sd0 || strip_comp_pend[c] !== 1'b0) begin
          errors = errors + 1; $display("FAIL: DUT0 strip%0d reset @%0t", c, $time);
        end
        for (b = 0; b < 5; b = b + 1)
          if (strip_eq_s1[c][b] !== 48'sd0
              || strip_eq_s2[c][b] !== 48'sd0
              || strip_eq_pend[c][b] !== 1'b0) begin
            errors = errors + 1; $display("FAIL: DUT0 strip%0d band%0d reset @%0t", c, b, $time);
          end
      end
      if (dut.u_xb.state !== 1'b0 || dut.u_xb.loaded !== 1'b0 || dut.u_xb.pend !== 1'b0
          || dut.u_xb.k !== 3'd0 || dut.u_xb.acc !== 48'sd0) begin
        errors = errors + 1; $display("FAIL: DUT0 xb reset @%0t", $time);
      end
      for (dd = 0; dd < ND0; dd = dd + 1)
        for (ss = 0; ss < NS0; ss = ss + 1)
          if (dut.u_xb.g_act[dd][ss] !== 32'd0 || dut.u_xb.g_prev[dd][ss] !== 32'd0
              || dut.u_xb.g_sh[dd][ss] !== 32'd0) begin
            errors = errors + 1; $display("FAIL: DUT0 table reset [%0d][%0d] @%0t", dd, ss, $time);
          end
      if (dut1.hold_valid !== 1'b0 || dut1.in_count !== 32'd0 || dut1.xb_count !== 32'd0
          || y1_out !== 192'sd0 || y1_valid !== 1'b0 || sat1_flag !== 8'b0
          || sat1_strip !== 8'b0 || x1_ready !== 1'b1 || dut1.u_xb.state !== 1'b0) begin
        errors = errors + 1; $display("FAIL: DUT1 reset state @%0t", $time);
      end
    end
  endtask

  // ---- DUT0 drivers ----
  task automatic send(input logic [NC0*24-1:0] v);
    integer guard;
    begin
      @(negedge clk); x_valid = 1'b1; x_in = v; cfg_we = 1'b0; cfg_commit = 1'b0;
      bypass_eq = 4'b0; bypass_band = 20'b0; bypass_comp = 4'b0;
      #1;
      guard = 0;
      while (x_ready !== 1'b1 && guard < 100000) begin @(negedge clk); #1; guard = guard + 1; end
      if (x_ready !== 1'b1) begin
        errors = errors + 1; $display("FAIL: send x_ready timeout @%0t", $time); $finish;
      end
      @(posedge clk);
      @(negedge clk); x_valid = 1'b0;
    end
  endtask

  task automatic send_rec_a(input integer n);
    integer f, s;
    reg [NC0*24-1:0] w;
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

  task automatic wr0(input logic [1:0] blk, input integer chan, input integer band,
                     input integer src, input integer addr, input logic signed [34:0] w,
                     input logic [2:0] ft, input logic det);
    begin
      @(negedge clk); x_valid = 1'b0; y_ready = 1'b1; cfg_we = 1'b1; cfg_block = blk;
      cfg_chan = chan[1:0]; cfg_band = band[2:0]; cfg_src = src[1:0]; cfg_addr = addr[2:0];
      cfg_wdata = w; cfg_ftype = ft; cfg_det = det; cfg_commit = 1'b0;
      @(negedge clk); cfg_we = 1'b0;
    end
  endtask

  task automatic commit0(input logic [1:0] blk, input integer chan, input integer band);
    begin
      @(negedge clk); x_valid = 1'b0; cfg_commit = 1'b1; cfg_block = blk;
      cfg_chan = chan[1:0]; cfg_band = band[2:0]; cfg_we = 1'b0;
      @(negedge clk); cfg_commit = 1'b0;
    end
  endtask

  task automatic load_identity0;
    integer dd;
    begin
      for (dd = 0; dd < ND0; dd = dd + 1) wr0(2'd2, dd, 0, dd, 0, U, 3'd0, 1'b0);
      commit0(2'd2, 0, 0);
    end
  endtask

  task automatic wait_out(input integer n);
    integer guard;
    begin
      guard = 0;
      while (oc < n && guard < 4000000) begin @(posedge clk); guard = guard + 1; end
      if (oc < n) begin errors = errors + 1; $display("FAIL: output timeout oc=%0d exp=%0d @%0t", oc, n, $time); end
    end
  endtask

  task automatic do_reset;
    begin
      @(negedge clk); rst = 1'b1;
      @(posedge clk); #1; chk_reset_cleared;
      @(negedge clk); rst = 1'b0; x_valid = 1'b0; x_in = 96'sd0; y_ready = 1'b1;
      hard_mute = 1'b0; bypass_eq = 4'b0; bypass_band = 20'b0; bypass_comp = 4'b0;
      cfg_we = 1'b0; cfg_commit = 1'b0; cfg_block = 2'd0; cfg_chan = 2'd0; cfg_band = 3'd0;
      cfg_src = 2'd0; cfg_addr = 3'd0; cfg_wdata = 35'sd0; cfg_ftype = 3'd0; cfg_det = 1'b0;
      sat_clear = 1'b0;
      #1; chk_known;
      oc = 0;
    end
  endtask

  // ---- DUT1 drivers ----
  function automatic logic [23:0] x1_word(input integer f, input integer s);
    x1_word = ((s*100003 + f*7919) % 2000001) - 1000000;
  endfunction

  task automatic send1(input integer f);
    integer s, guard;
    reg [NC1*24-1:0] w;
    begin
      w = 0;
      for (s = 0; s < NS1; s = s + 1) w[s*24 +: 24] = x1_word(f, s);
      @(negedge clk); x1_valid = 1'b1; x1_in = w; cfg1_we = 1'b0; cfg1_commit = 1'b0;
      #1;
      guard = 0;
      while (x1_ready !== 1'b1 && guard < 100000) begin @(negedge clk); #1; guard = guard + 1; end
      if (x1_ready !== 1'b1) begin errors = errors + 1; $display("FAIL: DUT1 send timeout @%0t", $time); $finish; end
      @(posedge clk);
      @(negedge clk); x1_valid = 1'b0;
    end
  endtask

  task automatic wr1(input integer dd, input integer ss, input logic [31:0] w);
    begin
      @(negedge clk); cfg1_we = 1'b1; cfg1_block = 2'd2; cfg1_chan = dd[2:0];
      cfg1_src = ss[2:0]; cfg1_wdata = $signed({3'b000, w}); x1_valid = 1'b0;
      @(negedge clk); cfg1_we = 1'b0;
    end
  endtask

  task automatic commit1;
    begin
      @(negedge clk); cfg1_commit = 1'b1; cfg1_block = 2'd2; x1_valid = 1'b0;
      @(negedge clk); cfg1_commit = 1'b0;
    end
  endtask

  task automatic wait_out1(input integer n);
    integer guard;
    begin
      guard = 0;
      while (oc1 < n && guard < 4000000) begin @(posedge clk); guard = guard + 1; end
      if (oc1 < n) begin errors = errors + 1; $display("FAIL: DUT1 output timeout oc1=%0d exp=%0d @%0t", oc1, n, $time); end
    end
  endtask

  // ---- main sequence ----
  initial begin
    oc = 0; oc1 = 0;
    repeat (3) @(posedge clk);
    #1;
    chk_reset_cleared;                 // X inputs during reset must not leak
    chk_known;

    @(negedge clk);
    rst = 1'b0; x_valid = 1'b0; x_in = 96'sd0; y_ready = 1'b1; hard_mute = 1'b0;
    bypass_eq = 4'b0; bypass_band = 20'b0; bypass_comp = 4'b0;
    cfg_we = 1'b0; cfg_commit = 1'b0; cfg_block = 2'd0; cfg_chan = 2'd0; cfg_band = 3'd0;
    cfg_src = 2'd0; cfg_addr = 3'd0; cfg_wdata = 35'sd0; cfg_ftype = 3'd0; cfg_det = 1'b0;
    #1;
    if (x_ready !== 1'b1) begin errors = errors + 1; $display("FAIL: x_ready not 1 after reset @%0t", $time); end
    repeat (4) begin
      @(negedge clk); chk_known;
      if (y_valid !== 1'b0 || y1_valid !== 1'b0) begin
        errors = errors + 1; $display("FAIL: spurious y_valid @%0t", $time);
      end
    end

    // ---- record A: unity identity (strips at reset unity), reset load no ramp ----
    load_identity0;
    send_rec_a(12);
    wait_out(12);
    for (i = 0; i < 12; i = i + 1) begin
      for (j = 0; j < NS0; j = j + 1)
        if (yq[i*ND0+j] !== (((j*7919 + i*104729 + 12345) % 16777215) - 8388607)
            && !(i == 0 && j == 0)) begin
          errors = errors + 1; $display("FAIL: A identity y[%0d][%0d] @%0t", i, j, $time);
        end
      if (fq[i] !== 4'b0 || sq[i] !== 4'b0) begin
        errors = errors + 1; $display("FAIL: A flags[%0d] @%0t", i, $time);
      end
    end
    if (yq[0] !== 24'sd8388607) begin
      errors = errors + 1; $display("FAIL: latency/beat correspondence (impulse beat0) @%0t", $time);
    end
    if (gr_meter !== 100'sd0) begin errors = errors + 1; $display("FAIL: A GR nonzero @%0t", $time); end
    chk_known;

    // ---- record A2: load 0dB bell EQ + ratio=1 COMP (unity) via config path ----
    do_reset;
    for (j = 0; j < 5; j = j + 1) begin
      for (i = 0; i < 8; i = i + 1) wr0(2'd0, 0, j, 0, i, eq_u[i], 3'd0, 1'b0);
      commit0(2'd0, 0, j);
    end
    for (i = 0; i < 8; i = i + 1) wr0(2'd1, 0, 0, 0, i, cp_u[i], 3'd0, 1'b0);
    commit0(2'd1, 0, 0);
    load_identity0;
    send_rec_a(12);
    wait_out(12);
    for (i = 0; i < 12; i = i + 1)
      for (j = 0; j < NS0; j = j + 1)
        if (yq[i*ND0+j] !== (((j*7919 + i*104729 + 12345) % 16777215) - 8388607)
            && !(i == 0 && j == 0)) begin
          errors = errors + 1; $display("FAIL: A2 unity-after-config y[%0d][%0d] @%0t", i, j, $time);
        end
    chk_known;

    // ---- hard_mute: emergency zero, deterministic resume ----
    @(negedge clk); hard_mute = 1'b1;
    send_rec_a(1);
    wait_out(13);
    if (yq[12*ND0] !== 24'sd0 || yq[12*ND0+1] !== 24'sd0 || fq[12] !== 4'b0) begin
      errors = errors + 1; $display("FAIL: hard_mute output not zero @%0t", $time);
    end
    @(negedge clk); hard_mute = 1'b0;
    chk_known;

    // ---- record B: atomic mid-record route commit @10, RAMP=8 (unity strips) ----
    do_reset;
    load_identity0;
    for (i = 0; i < 10; i = i + 1) begin
      w_tmp = 0;
      for (j = 0; j < NS0; j = j + 1) w_tmp[j*24 +: 24] = g_xB[i*NS0+j];
      send(w_tmp);
    end
    wr0(2'd2, 0, 0, 0, 0, 35'sd0, 3'd0, 1'b0); wr0(2'd2, 0, 0, 1, 0, U, 3'd0, 1'b0);
    wr0(2'd2, 1, 0, 1, 0, 35'sd0, 3'd0, 1'b0); wr0(2'd2, 1, 0, 2, 0, U, 3'd0, 1'b0);
    wr0(2'd2, 2, 0, 2, 0, U/2, 3'd0, 1'b0);
    commit0(2'd2, 0, 0);
    for (i = 10; i < 26; i = i + 1) begin
      w_tmp = 0;
      for (j = 0; j < NS0; j = j + 1) w_tmp[j*24 +: 24] = g_xB[i*NS0+j];
      send(w_tmp);
    end
    wait_out(26);
    for (i = 0; i < 26*ND0; i = i + 1)
      if (yq[i] !== g_yB[i]) begin
        errors = errors + 1; $display("FAIL: B y[%0d]=%0d exp=%0d @%0t", i, yq[i], g_yB[i], $time);
      end
    for (i = 0; i < 26; i = i + 1)
      if (fq[i] !== 4'b0 || sq[i] !== 4'b0) begin
        errors = errors + 1; $display("FAIL: B flags[%0d] @%0t", i, $time);
      end
    for (j = 0; j < 3; j = j + 1) begin
      fc = -1;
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

    // ---- record C: overdrive saturation (dst0 = src0+src1) ----
    do_reset;
    wr0(2'd2, 0, 0, 0, 0, U, 3'd0, 1'b0); wr0(2'd2, 0, 0, 1, 0, U, 3'd0, 1'b0);
    wr0(2'd2, 1, 0, 1, 0, U, 3'd0, 1'b0); wr0(2'd2, 2, 0, 2, 0, U, 3'd0, 1'b0);
    wr0(2'd2, 3, 0, 3, 0, U, 3'd0, 1'b0);
    commit0(2'd2, 0, 0);
    for (i = 0; i < 8; i = i + 1) begin
      w_tmp = 0;
      for (j = 0; j < NS0; j = j + 1) w_tmp[j*24 +: 24] = g_xC[i*NS0+j];
      send(w_tmp);
    end
    wait_out(8);
    for (i = 0; i < 8*ND0; i = i + 1)
      if (yq[i] !== g_yC[i]) begin
        errors = errors + 1; $display("FAIL: C y[%0d]=%0d exp=%0d @%0t", i, yq[i], g_yC[i], $time);
      end
    for (i = 0; i < 8; i = i + 1)
      if (fq[i] !== 4'b0001 || sq[i] !== 4'b0000) begin
        errors = errors + 1; $display("FAIL: C flags[%0d]=%b/%b exp=0001/0000 @%0t", i, fq[i], sq[i], $time);
      end
    if (sat_sticky !== 1'b1) begin errors = errors + 1; $display("FAIL: sat_sticky not set @%0t", $time); end
    @(negedge clk); sat_clear = 1'b1;
    @(posedge clk); #1;
    if (sat_sticky !== 1'b0) begin errors = errors + 1; $display("FAIL: sat_clear @%0t", $time); end
    @(negedge clk); sat_clear = 1'b0;
    chk_known;

    // ---- backpressure: fork/join stalls (#1 settle, force y_ready before join) ----
    do_reset;
    load_identity0;
    oc = 0;
    fork
      begin send_rec_a(12); end
      begin
        repeat (6000) begin
          @(negedge clk);
          y_ready = (($random % 3) != 0);
          #1; chk_known;
        end
        @(negedge clk); y_ready = 1'b1; #1;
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

    // ---- mid-stream synchronous reset (must NOT act asynchronously) ----
    oc = 0;
    send_rec_a(4);
    @(negedge clk);
    begin : mid_reset
      reg [31:0] cap;
      cap = dut.u_xb.g_act[0][0];
      rst = 1'b1;
      #1;
      if (dut.u_xb.g_act[0][0] !== cap) begin
        errors = errors + 1; $display("FAIL: reset acted asynchronously @%0t", $time);
      end
      @(posedge clk); #1;
      chk_reset_cleared;
      @(negedge clk); rst = 1'b0; y_ready = 1'b1;
    end
    oc = 0;
    load_identity0;
    send_rec_a(12);
    wait_out(12);
    for (i = 0; i < 12; i = i + 1)
      for (j = 0; j < NS0; j = j + 1)
        if (yq[i*ND0+j] !== (((j*7919 + i*104729 + 12345) % 16777215) - 8388607)
            && !(i == 0 && j == 0)) begin
          errors = errors + 1; $display("FAIL: post-reset identity y[%0d][%0d] @%0t", i, j, $time);
        end
    chk_known;

    // ---- reset aborts a pending (stalled) output ----
    oc = 0;
    @(negedge clk); y_ready = 1'b0;
    send_rec_a(1);
    begin : abort_wait
      integer guard; guard = 0;
      while (y_valid !== 1'b1 && guard < 20000) begin @(negedge clk); guard = guard + 1; end
    end
    #1;
    if (y_valid !== 1'b1) begin errors = errors + 1; $display("FAIL: expected pending output @%0t", $time); end
    if (x_ready !== 1'b0) begin errors = errors + 1; $display("FAIL: backpressure missing @%0t", $time); end
    rst = 1'b1;
    @(posedge clk); #1;
    chk_reset_cleared;
    @(negedge clk); rst = 1'b0; y_ready = 1'b1;
    @(negedge clk); chk_known;

    // ---- DUT1 (8ch / 8x8): unity + atomic commit structural ----
    oc1 = 0;
    for (i = 0; i < NS1; i = i + 1) wr1(i, i, U);
    commit1;
    for (i = 0; i < 10; i = i + 1) send1(i);
    wr1(0, 0, 32'd0); wr1(0, 1, U);
    wr1(7, 7, 32'd0); wr1(7, 6, U);
    commit1;
    for (i = 10; i < 26; i = i + 1) send1(i);
    wait_out1(26);
    for (i = 0; i < 26; i = i + 1) begin
      if (f1q[i] !== 8'b0) begin errors = errors + 1; $display("FAIL: DUT1 sat[%0d] @%0t", i, $time); end
      for (j = 1; j < 7; j = j + 1)
        if (y1q[i*ND1+j] !== x1_word(i, j)) begin
          errors = errors + 1; $display("FAIL: DUT1 untouched dst%0d beat%0d @%0t", j, i, $time);
        end
      if (i < 10)
        if (y1q[i*ND1] !== x1_word(i, 0) || y1q[i*ND1+7] !== x1_word(i, 7)) begin
          errors = errors + 1; $display("FAIL: DUT1 pre-commit beat%0d @%0t", i, $time);
        end
    end
    begin : dut1_atomic
      integer fc0, fc7;
      fc0 = -1; fc7 = -1;
      for (i = 0; i < 26; i = i + 1) begin
        if (fc0 < 0 && y1q[i*ND1] !== x1_word(i, 0)) fc0 = i;
        if (fc7 < 0 && y1q[i*ND1+7] !== x1_word(i, 7)) fc7 = i;
      end
      if (fc0 != 10 || fc7 != 10) begin
        errors = errors + 1; $display("FAIL: DUT1 non-atomic fc0=%0d fc7=%0d @%0t", fc0, fc7, $time);
      end
    end
    for (i = 17; i < 26; i = i + 1)
      if (y1q[i*ND1] !== x1_word(i, 1) || y1q[i*ND1+7] !== x1_word(i, 6)) begin
        errors = errors + 1; $display("FAIL: DUT1 endpoint beat%0d @%0t", i, $time);
      end
    chk_known;

    if (errors == 0) $display("TB_M3A_RESET: PASS (0 errors)");
    else             $display("TB_M3A_RESET: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #200000000;
    $display("TB_M3A_RESET: FAIL (timeout)");
    $finish;
  end

endmodule
