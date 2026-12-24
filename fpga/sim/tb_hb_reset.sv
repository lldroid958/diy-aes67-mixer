// -----------------------------------------------------------------------------
// tb_hb_reset — 4-state Icarus Verilog reset/X-propagation test for halfband_fir.
//
// Golden vectors below were generated from the FROZEN contract prototype
// (fpga/golden/contracts/halfband_fir.yaml quantized_words_q1_23) via the
// hb_bit_accurate structure; fpga/golden/ is NOT modified.
//
// Build/run (repo root; artifacts stay in build/, AGENTS.md §2.3):
//   iverilog -g2012 -o build/tb_hb_reset.vvp \
//       fpga/rtl/halfband_fir.sv fpga/sim/tb_hb_reset.sv
//   vvp build/tb_hb_reset.vvp        # prints "TB_HB_RESET: PASS" on success
// -----------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_hb_reset;

  logic clk = 1'b0;
  logic rst = 1'b1;
  logic signed [23:0] x_in = {24{1'bx}};
  logic x_chan = 1'bx;
  logic x_valid = 1'bx;
  wire  x_ready;
  wire signed [23:0] y_out;
  wire [0:0] y_chan;
  wire y_valid;
  logic y_ready = 1'b0;
  wire sat_flag;
  logic mode = 1'bx;
  logic coef_we = 1'b0;
  logic [3:0] coef_addr = {4{1'bx}};
  logic signed [23:0] coef_wdata = {24{1'bx}};

  integer errors = 0;
  integer i, oc;
  reg signed [23:0] yq [0:511];
  reg fq [0:511];
  reg cur_mode;

  halfband_fir #(.FS_HZ(96000), .NUM_CHANNELS(1), .SEQ_CYCLES_PER_PAIR(1)) dut (.*);

  always #5 clk = ~clk;

  // ---- frozen prototype pair words (contract quantized_words_q1_23) ---------
  reg signed [23:0] g_words [0:11];
  // ---- golden vectors (generated from hb_bit_accurate, frozen contract) -----
  reg signed [23:0] g_iy_imp [0:63];   // interp impulse x[0]=FS, 32 inputs
  reg signed [23:0] g_dy_c   [0:20];   // decim center impulse x[0]=FS, 64 inputs
  reg signed [23:0] g_dy_p   [0:20];   // decim pair impulse x[1]=FS, 64 inputs
  reg signed [23:0] g_xir    [0:23];   // random interp input (seed 42, rated)
  reg signed [23:0] g_iy_r   [0:47];   // random interp output
  reg signed [23:0] g_xdr    [0:47];   // random decim input (seed 42, rated)
  reg signed [23:0] g_dy_r   [0:23];   // random decim output
  reg signed [23:0] g_xz     [0:63];   // zero-coeff decim center pattern
  reg signed [23:0] g_yz     [0:20];   // zero-coeff decim center output
  reg signed [23:0] g_odd    [0:23];   // zero-coeff interp odd expectation

  initial begin
    g_words[0]=24'sd2648841;  g_words[1]=-24'sd827845;  g_words[2]=24'sd436031;
    g_words[3]=-24'sd255221;  g_words[4]=24'sd151102;   g_words[5]=-24'sd86757;
    g_words[6]=24'sd46949;    g_words[7]=-24'sd23293;   g_words[8]=24'sd10220;
    g_words[9]=-24'sd3733;    g_words[10]=24'sd991;     g_words[11]=-24'sd106;

    g_iy_imp[0]=-24'sd212;     g_iy_imp[1]=24'sd0;        g_iy_imp[2]=24'sd1982;
    g_iy_imp[3]=24'sd0;        g_iy_imp[4]=-24'sd7466;    g_iy_imp[5]=24'sd0;
    g_iy_imp[6]=24'sd20440;    g_iy_imp[7]=24'sd0;        g_iy_imp[8]=-24'sd46586;
    g_iy_imp[9]=24'sd0;        g_iy_imp[10]=24'sd93898;   g_iy_imp[11]=24'sd0;
    g_iy_imp[12]=-24'sd173514; g_iy_imp[13]=24'sd0;       g_iy_imp[14]=24'sd302204;
    g_iy_imp[15]=24'sd0;       g_iy_imp[16]=-24'sd510442; g_iy_imp[17]=24'sd0;
    g_iy_imp[18]=24'sd872062;  g_iy_imp[19]=24'sd0;       g_iy_imp[20]=-24'sd1655690;
    g_iy_imp[21]=24'sd0;       g_iy_imp[22]=24'sd5297681; g_iy_imp[23]=24'sd8388607;
    g_iy_imp[24]=24'sd5297681; g_iy_imp[25]=24'sd0;       g_iy_imp[26]=-24'sd1655690;
    g_iy_imp[27]=24'sd0;       g_iy_imp[28]=24'sd872062;  g_iy_imp[29]=24'sd0;
    g_iy_imp[30]=-24'sd510442; g_iy_imp[31]=24'sd0;       g_iy_imp[32]=24'sd302204;
    g_iy_imp[33]=24'sd0;       g_iy_imp[34]=-24'sd173514; g_iy_imp[35]=24'sd0;
    g_iy_imp[36]=24'sd93898;   g_iy_imp[37]=24'sd0;       g_iy_imp[38]=-24'sd46586;
    g_iy_imp[39]=24'sd0;       g_iy_imp[40]=24'sd20440;   g_iy_imp[41]=24'sd0;
    g_iy_imp[42]=-24'sd7466;   g_iy_imp[43]=24'sd0;       g_iy_imp[44]=24'sd1982;
    g_iy_imp[45]=24'sd0;       g_iy_imp[46]=-24'sd212;    g_iy_imp[47]=24'sd0;
    for (i=48;i<64;i=i+1) g_iy_imp[i]=24'sd0;

    g_dy_c[0]=24'sd4194304; for (i=1;i<21;i=i+1) g_dy_c[i]=24'sd0;

    g_dy_p[0]=24'sd2648841;  g_dy_p[1]=24'sd2648841;  g_dy_p[2]=-24'sd827845;
    g_dy_p[3]=24'sd436031;   g_dy_p[4]=-24'sd255221;  g_dy_p[5]=24'sd151102;
    g_dy_p[6]=-24'sd86757;   g_dy_p[7]=24'sd46949;    g_dy_p[8]=-24'sd23293;
    g_dy_p[9]=24'sd10220;    g_dy_p[10]=-24'sd3733;   g_dy_p[11]=24'sd991;
    g_dy_p[12]=-24'sd106;    for (i=13;i<21;i=i+1) g_dy_p[i]=24'sd0;

    g_xir[0]=24'sd1616709;   g_xir[1]=-24'sd2813279;  g_xir[2]=-24'sd3537386;
    g_xir[3]=24'sd2473385;   g_xir[4]=-24'sd1440078;  g_xir[5]=-24'sd1692890;
    g_xir[6]=-24'sd1874764;  g_xir[7]=-24'sd2576663;  g_xir[8]=24'sd2430777;
    g_xir[9]=-24'sd2887400;  g_xir[10]=24'sd1929375;  g_xir[11]=24'sd2465980;
    g_xir[12]=24'sd3736953;  g_xir[13]=24'sd827675;   g_xir[14]=-24'sd3017896;
    g_xir[15]=24'sd1206219;  g_xir[16]=-24'sd207855;  g_xir[17]=-24'sd3480579;
    g_xir[18]=-24'sd3497234; g_xir[19]=-24'sd2961219; g_xir[20]=-24'sd1913123;
    g_xir[21]=-24'sd1795490; g_xir[22]=24'sd492036;   g_xir[23]=24'sd1302908;

    g_iy_r[0]=-24'sd41;      g_iy_r[1]=24'sd0;        g_iy_r[2]=24'sd453;
    g_iy_r[3]=24'sd0;        g_iy_r[4]=-24'sd2014;    g_iy_r[5]=24'sd0;
    g_iy_r[6]=24'sd5545;     g_iy_r[7]=24'sd0;        g_iy_r[8]=-24'sd12064;
    g_iy_r[9]=24'sd0;        g_iy_r[10]=24'sd22602;   g_iy_r[11]=24'sd0;
    g_iy_r[12]=-24'sd38331;  g_iy_r[13]=24'sd0;       g_iy_r[14]=24'sd60722;
    g_iy_r[15]=24'sd0;       g_iy_r[16]=-24'sd94000;  g_iy_r[17]=24'sd0;
    g_iy_r[18]=24'sd152314;  g_iy_r[19]=24'sd0;       g_iy_r[20]=-24'sd295129;
    g_iy_r[21]=24'sd0;       g_iy_r[22]=24'sd1043376; g_iy_r[23]=24'sd1616709;
    g_iy_r[24]=24'sd214455;  g_iy_r[25]=-24'sd2813279;g_iy_r[26]=-24'sd4832257;
    g_iy_r[27]=-24'sd3537386;g_iy_r[28]=24'sd90522;   g_iy_r[29]=24'sd2473385;
    g_iy_r[30]=24'sd1418761; g_iy_r[31]=-24'sd1440078;g_iy_r[32]=-24'sd2782896;
    g_iy_r[33]=-24'sd1692890;g_iy_r[34]=-24'sd646968; g_iy_r[35]=-24'sd1874764;
    g_iy_r[36]=-24'sd3685835;g_iy_r[37]=-24'sd2576663;g_iy_r[38]=24'sd1010624;
    g_iy_r[39]=24'sd2430777; g_iy_r[40]=-24'sd245729; g_iy_r[41]=-24'sd2887400;
    g_iy_r[42]=-24'sd1502303;g_iy_r[43]=24'sd1929375; g_iy_r[44]=24'sd3241454;
    g_iy_r[45]=24'sd2465980; g_iy_r[46]=24'sd2520271; g_iy_r[47]=24'sd3736953;

    g_xdr[0]=-24'sd3524592;  g_xdr[1]=24'sd960873;    g_xdr[2]=-24'sd2079220;
    g_xdr[3]=24'sd2259216;   g_xdr[4]=24'sd1704434;   g_xdr[5]=24'sd2135949;
    g_xdr[6]=24'sd824109;    g_xdr[7]=-24'sd228004;   g_xdr[8]=-24'sd1898002;
    g_xdr[9]=24'sd21047;     g_xdr[10]=24'sd1195927;  g_xdr[11]=-24'sd1413559;
    g_xdr[12]=24'sd3042803;  g_xdr[13]=24'sd3545028;  g_xdr[14]=-24'sd3692676;
    g_xdr[15]=24'sd2618146;  g_xdr[16]=24'sd3012510;  g_xdr[17]=-24'sd2407872;
    g_xdr[18]=24'sd2109226;  g_xdr[19]=-24'sd202045;  g_xdr[20]=-24'sd892963;
    g_xdr[21]=-24'sd1416238; g_xdr[22]=-24'sd2442935; g_xdr[23]=-24'sd1941009;
    g_xdr[24]=24'sd2657461;  g_xdr[25]=-24'sd923632;  g_xdr[26]=-24'sd2889790;
    g_xdr[27]=-24'sd2969183; g_xdr[28]=-24'sd560130;  g_xdr[29]=-24'sd2935876;
    g_xdr[30]=-24'sd735854;  g_xdr[31]=24'sd3362107;  g_xdr[32]=-24'sd861882;
    g_xdr[33]=24'sd1317230;  g_xdr[34]=-24'sd1528230; g_xdr[35]=24'sd3023491;
    g_xdr[36]=-24'sd3382703; g_xdr[37]=24'sd2374242;  g_xdr[38]=24'sd106744;
    g_xdr[39]=24'sd751016;   g_xdr[40]=-24'sd2700074; g_xdr[41]=-24'sd571815;
    g_xdr[42]=-24'sd3086168; g_xdr[43]=24'sd883661;   g_xdr[44]=-24'sd1287834;
    g_xdr[45]=24'sd3210359;  g_xdr[46]=24'sd1526221;  g_xdr[47]=24'sd1441328;

    g_dy_r[0]=-24'sd1539295; g_dy_r[1]=-24'sd286716;  g_dy_r[2]=24'sd2234769;
    g_dy_r[3]=24'sd730698;   g_dy_r[4]=-24'sd936846;  g_dy_r[5]=24'sd100631;
    g_dy_r[6]=24'sd1761587;  g_dy_r[7]=24'sd507976;   g_dy_r[8]=24'sd1126681;
    g_dy_r[9]=24'sd270711;   g_dy_r[10]=-24'sd574505; g_dy_r[11]=-24'sd2300874;
    g_dy_r[12]=24'sd669302;  g_dy_r[13]=-24'sd2136434;g_dy_r[14]=-24'sd2409751;
    g_dy_r[15]=24'sd3671;    g_dy_r[16]=24'sd993528;  g_dy_r[17]=24'sd17796;
    g_dy_r[18]=24'sd9587;    g_dy_r[19]=24'sd714764;  g_dy_r[20]=-24'sd1299720;
    g_dy_r[21]=-24'sd1748866;g_dy_r[22]=24'sd594219;  g_dy_r[23]=24'sd2099373;

    for (i=0;i<64;i=i+1) g_xz[i] = ((i*37)%2000)-1000;
    g_yz[0]=-24'sd500;  g_yz[1]=-24'sd463;  g_yz[2]=-24'sd426;  g_yz[3]=-24'sd389;
    g_yz[4]=-24'sd352;  g_yz[5]=-24'sd315;  g_yz[6]=-24'sd278;  g_yz[7]=-24'sd241;
    g_yz[8]=-24'sd204;  g_yz[9]=-24'sd167;  g_yz[10]=-24'sd130; g_yz[11]=-24'sd93;
    g_yz[12]=-24'sd56;  g_yz[13]=-24'sd19;  g_yz[14]=24'sd18;   g_yz[15]=24'sd55;
    g_yz[16]=24'sd92;   g_yz[17]=24'sd129;  g_yz[18]=24'sd166;  g_yz[19]=24'sd203;
    g_yz[20]=24'sd240;

    for (i=0;i<24;i=i+1) g_odd[i] = (i>=11) ? g_xir[i-11] : 24'sd0;
  end

`ifdef DUMP
  initial begin
    $dumpfile("build/tb_hb_reset.vcd");
    $dumpvars(0, tb_hb_reset);
  end
`endif

  // ---- output capture monitor ----------------------------------------------
  always @(posedge clk) begin
    if (!rst && y_valid && y_ready) begin
      yq[oc] = y_out; fq[oc] = sat_flag; oc = oc + 1;
    end
  end

  task automatic chk_known;
    begin
      if ((^{y_out, sat_flag, y_valid, x_ready, y_chan, dut.state, dut.mode_act,
             dut.dl[0][0], dut.dl[0][46], dut.ph_arr[0], dut.fill_arr[0],
             dut.acc, dut.p, dut.ccnt, dut.coeff[0], dut.coeff[11]}) === 1'bx) begin
        errors = errors + 1;
        $display("FAIL: X/Z propagation @%0t", $time);
      end
    end
  endtask

  task automatic chk_reset_cleared;
    begin
      if (dut.state !== 2'd0)     begin errors=errors+1; $display("FAIL: state not IDLE @%0t", $time); end
      if (dut.mode_act !== 1'b0)  begin errors=errors+1; $display("FAIL: mode_act not cleared @%0t", $time); end
      if (dut.p !== 4'd0)         begin errors=errors+1; $display("FAIL: p not cleared @%0t", $time); end
      if (dut.ccnt !== 1'd0)      begin errors=errors+1; $display("FAIL: ccnt not cleared @%0t", $time); end
      if (dut.acc !== 48'sd0)     begin errors=errors+1; $display("FAIL: acc not cleared @%0t", $time); end
      if (y_out !== 24'sd0)       begin errors=errors+1; $display("FAIL: y_out not cleared @%0t", $time); end
      if (y_valid !== 1'b0)       begin errors=errors+1; $display("FAIL: y_valid not cleared @%0t", $time); end
      if (sat_flag !== 1'b0)      begin errors=errors+1; $display("FAIL: sat_flag not cleared @%0t", $time); end
      if (mode === 1'b0 && x_ready !== 1'b1) begin errors=errors+1; $display("FAIL: x_ready not 1 after reset @%0t", $time); end
      if (dut.ph_arr[0] !== 1'b0) begin errors=errors+1; $display("FAIL: ph not cleared @%0t", $time); end
      if (dut.fill_arr[0] !== 5'd0) begin errors=errors+1; $display("FAIL: fill not cleared @%0t", $time); end
      if (dut.dl[0][0] !== 24'sd0 || dut.dl[0][46] !== 24'sd0) begin
        errors=errors+1; $display("FAIL: delay line not cleared @%0t", $time); end
      if (dut.coeff[0] !== 24'sd0 || dut.coeff[11] !== 24'sd0) begin
        errors=errors+1; $display("FAIL: coeff bank not cleared @%0t", $time); end
    end
  endtask

  task automatic send(input logic signed [23:0] v);
    integer guard;
    begin
      @(negedge clk); x_valid = 1'b1; x_in = v; x_chan = 1'b0;
      #1; // let concurrent negedge drivers (e.g. y_ready) settle combinational x_ready
      guard = 0;
      while (x_ready !== 1'b1 && guard < 10000) begin
        @(negedge clk);
        #1;
        guard = guard + 1;
      end
      if (x_ready !== 1'b1) begin
        errors = errors + 1;
        $display("FAIL: send x_ready timeout @%0t (state=%0d y_valid=%0b y_ready=%0b mode=%0b mode_act=%0b)",
                 $time, dut.state, y_valid, y_ready, mode, dut.mode_act);
        $finish;
      end
      @(posedge clk);                 // acceptance edge
      @(negedge clk); x_valid = 1'b0;
    end
  endtask

  task automatic wait_out(input integer n);
    integer guard;
    begin
      guard = 0;
      while (oc < n && guard < 200000) begin @(posedge clk); guard = guard + 1; end
      if (oc < n) begin errors=errors+1; $display("FAIL: output timeout oc=%0d exp=%0d @%0t", oc, n, $time); end
    end
  endtask

  task automatic set_mode(input logic m);
    integer guard;
    begin
      @(negedge clk); mode = m; x_valid = 1'b0; y_ready = 1'b1;
      guard = 0;
      while (dut.mode_act !== m && guard < 1000) begin @(negedge clk); guard = guard + 1; end
      @(negedge clk);
      cur_mode = m;
      if (x_ready !== 1'b1) begin errors=errors+1; $display("FAIL: x_ready not 1 after mode commit @%0t", $time); end
    end
  endtask

  task automatic flush;   // flush delay line via mode toggle, keep coeff bank
    logic orig_mode;
    begin
      orig_mode = cur_mode;
      set_mode(~orig_mode);
      set_mode(orig_mode);
    end
  endtask

  task automatic load_coeffs;
    integer w;
    begin
      for (w = 0; w < 12; w = w + 1) begin
        @(negedge clk); coef_we = 1'b1; coef_addr = w[3:0]; coef_wdata = g_words[w]; x_valid = 1'b0;
        @(negedge clk); coef_we = 1'b0;
      end
    end
  endtask

  reg signed [23:0] g_cmp [0:511];
  task automatic cmp(input integer n);  // compare yq[0..n-1] against g_cmp
    integer k;
    begin
      for (k = 0; k < n; k = k + 1) begin
        if (yq[k] !== g_cmp[k]) begin
          errors=errors+1; $display("FAIL: y[%0d]=%0d exp=%0d @%0t", k, yq[k], g_cmp[k], $time);
        end
        if (fq[k] !== 1'b0) begin errors=errors+1; $display("FAIL: sat_flag[%0d] @%0t", k, $time); end
      end
    end
  endtask

  task automatic set_cmp_interp_imp; begin for(i=0;i<64;i=i+1) g_cmp[i]=g_iy_imp[i]; end endtask
  task automatic set_cmp_iy_r;       begin for(i=0;i<48;i=i+1) g_cmp[i]=g_iy_r[i];   end endtask
  task automatic set_cmp_dy_c;       begin for(i=0;i<21;i=i+1) g_cmp[i]=g_dy_c[i];   end endtask
  task automatic set_cmp_dy_p;       begin for(i=0;i<21;i=i+1) g_cmp[i]=g_dy_p[i];   end endtask
  task automatic set_cmp_dy_r;       begin for(i=0;i<24;i=i+1) g_cmp[i]=g_dy_r[i];   end endtask
  task automatic set_cmp_yz;         begin for(i=0;i<21;i=i+1) g_cmp[i]=g_yz[i];     end endtask

  initial begin
    oc = 0; cur_mode = 1'b0;
    repeat (3) @(posedge clk);
    #1;
    chk_reset_cleared;

    @(negedge clk);
    rst = 1'b0; x_valid = 1'b0; x_in = 24'sd0; x_chan = 1'b0; y_ready = 1'b1;
    mode = 1'b0; coef_we = 1'b0; coef_addr = 4'd0; coef_wdata = 24'sd0;
    #1;
    if (x_ready !== 1'b1) begin errors=errors+1; $display("FAIL: x_ready not 1 after reset+mode @%0t", $time); end
    repeat (4) begin
      @(negedge clk);
      chk_known;
      if (y_valid !== 1'b0) begin errors=errors+1; $display("FAIL: spurious y_valid @%0t", $time); end
    end

    // ---- zero-coeff interp: even==0, odd==x[m-11] (wire+delay) -------------
    oc = 0;
    for (i = 0; i < 24; i = i + 1) send(g_xir[i]);
    wait_out(48);
    for (i = 0; i < 24; i = i + 1) begin
      if (yq[2*i] !== 24'sd0) begin errors=errors+1; $display("FAIL: zero-coeff even[%0d] @%0t", i, $time); end
      if (yq[2*i+1] !== g_odd[i]) begin errors=errors+1; $display("FAIL: zero-coeff odd[%0d]=%0d exp=%0d @%0t", i, yq[2*i+1], g_odd[i], $time); end
    end
    chk_known;

    // ---- zero-coeff decim: center path y[m]=(x[2m]+1)>>1 -------------------
    set_mode(1'b1);
    oc = 0;
    for (i = 0; i < 64; i = i + 1) send(g_xz[i]);
    wait_out(21);
    set_cmp_yz; cmp(21);
    chk_known;

    // ---- load frozen prototype, interp impulse -----------------------------
    set_mode(1'b0);
    load_coeffs;
    oc = 0;
    for (i = 0; i < 32; i = i + 1) send((i==0) ? 24'sd8388607 : 24'sd0);
    wait_out(64);
    set_cmp_interp_imp; cmp(64);
    chk_known;

    // ---- decim center impulse x[0]=FS --------------------------------------
    set_mode(1'b1);
    oc = 0;
    for (i = 0; i < 64; i = i + 1) send((i==0) ? 24'sd8388607 : 24'sd0);
    wait_out(21);
    set_cmp_dy_c; cmp(21);

    // ---- decim pair impulse x[1]=FS (flush via mode toggle) ----------------
    flush;
    oc = 0;
    for (i = 0; i < 64; i = i + 1) send((i==1) ? 24'sd8388607 : 24'sd0);
    wait_out(21);
    set_cmp_dy_p; cmp(21);
    chk_known;

    // ---- random interp -----------------------------------------------------
    set_mode(1'b0);
    oc = 0;
    for (i = 0; i < 24; i = i + 1) send(g_xir[i]);
    wait_out(48);
    set_cmp_iy_r; cmp(48);

    // ---- random decim (record + 23 zero pad) -------------------------------
    set_mode(1'b1);
    oc = 0;
    for (i = 0; i < 48; i = i + 1) send(g_xdr[i]);
    for (i = 0; i < 23; i = i + 1) send(24'sd0);
    wait_out(24);
    set_cmp_dy_r; cmp(24);
    chk_known;

    // ---- backpressure / valid-ready stalls (interp random) -----------------
    set_mode(1'b0);
    oc = 0;
    fork
      begin
        for (i = 0; i < 24; i = i + 1) send(g_xir[i]);
      end
      begin
        repeat (600) begin
          @(negedge clk);
          y_ready = (($random % 3) != 0);
          chk_known;
        end
        @(negedge clk);
        y_ready = 1'b1;
      end
    join
    y_ready = 1'b1;
    wait_out(48);
    set_cmp_iy_r; cmp(48);

    // ---- mid-stream synchronous reset (async-acting check) -----------------
    set_mode(1'b1);
    oc = 0;
    for (i = 0; i < 40; i = i + 1) send(g_xdr[i]);
    @(negedge clk);
    begin : mid_reset
      reg signed [23:0] cap;
      cap = dut.dl[0][0];
      rst = 1'b1;
      #1;
      if (dut.dl[0][0] !== cap) begin errors=errors+1; $display("FAIL: reset acted asynchronously @%0t", $time); end
      @(posedge clk); #1;
      chk_reset_cleared;
      @(negedge clk); rst = 1'b0;
    end
    // reload coeffs after reset, re-verify a short interp record
    load_coeffs;
    set_mode(1'b0);
    oc = 0;
    for (i = 0; i < 24; i = i + 1) send(g_xir[i]);
    wait_out(48);
    set_cmp_iy_r; cmp(48);
    chk_known;

    // ---- reset aborts a pending (stalled) output ---------------------------
    flush;
    oc = 0;
    @(negedge clk); x_valid = 1'b1; x_in = 24'sd1616709; y_ready = 1'b1;
    @(negedge clk); x_valid = 1'b0;
    // wait for the even output to be pending, then stall it
    begin : abort_wait
      integer guard; guard = 0;
      while (y_valid !== 1'b1 && guard < 1000) begin @(negedge clk); guard = guard + 1; end
    end
    @(negedge clk); y_ready = 1'b0; #1;
    if (y_valid !== 1'b1) begin errors=errors+1; $display("FAIL: expected pending output @%0t", $time); end
    if (x_ready !== 1'b0) begin errors=errors+1; $display("FAIL: backpressure missing @%0t", $time); end
    rst = 1'b1;
    @(posedge clk); #1;
    chk_reset_cleared;
    @(negedge clk); rst = 1'b0; y_ready = 1'b1;
    @(negedge clk); chk_known;

    if (errors == 0) $display("TB_HB_RESET: PASS (0 errors)");
    else             $display("TB_HB_RESET: FAIL (%0d errors)", errors);
    $finish;
  end

  initial begin
    #2000000;
    $display("TB_HB_RESET: FAIL (timeout)");
    $finish;
  end

endmodule
