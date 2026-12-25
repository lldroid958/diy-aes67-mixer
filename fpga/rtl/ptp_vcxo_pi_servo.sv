// -----------------------------------------------------------------------------
// ptp_vcxo_pi_servo -- PTPv2 -> 24.576 MHz VCXO 16-bit DAC PI servo (Milestone M2)
//
// Spec     : spec/sections/e-verification-and-standards.md
//            M2: < +/-1 us offset, < 1 ppm drift, clean holdover, GM switchover.
// Ownership: ECO-001 / GAP-01 -- Artix-7 FPGA owns the VCXO DAC.
// Plant    : docs/08-analog-headroom-and-clock-servo.md §2 -- 24.576 MHz VCXO
//            +/-50 ppm pull, 16-bit DAC (DAC8571/AD5693R or DAC8551/AD5662),
//            100 ppm / 65536 = 0.0015259 ppm/LSB (~1.5 ppb).
// Oracle   : tools/sim_ptp_vcxo_servo.py :: PtpVcxoPiServoTwin (bit-accurate).
// Standards: docs/13-fpga-dsp-rtl-acceptance-standards.md -- 4-state sync reset,
//            control-logic formal; Tier-1 bit-exactness owned by the scoreboard.
//
// Reset: synchronous active-low; dac_code=0x8000, acc=0, locked=0, sats=0,
//   dac_valid=0, counters=0. Synthesis resource/timing: PENDING (AGENTS §2.1).
// -----------------------------------------------------------------------------
`default_nettype none

module ptp_vcxo_pi_servo #(
    parameter int unsigned RATE_SHIFT       = 4,        // fs = 2^RATE_SHIFT Hz (0..7)
    parameter int unsigned PHASE_CLAMP_NS   = 1000000,  // symmetric clamp (<= 2^31-1)
    parameter int unsigned LOCK_THRESH_NS   = 500,
    parameter int unsigned UNLOCK_THRESH_NS = 1000,
    parameter int unsigned LOCK_COUNT       = 64,       // >= 1
    parameter int unsigned P_BLANK_UPDATES  = 8
) (
    input  wire  logic               clk,
    input  wire  logic               rst_n,
    input  wire  logic               sample_valid,
    input  wire  logic signed [31:0] phase_err_ns,
    input  wire  logic               holdover_en,
    input  wire  logic               gm_switch_pulse,
    input  wire  logic [15:0]        kp_q,
    input  wire  logic [15:0]        ki_q,
    input  wire  logic [15:0]        max_step_lsb,
    output logic [15:0]              dac_code,
    output logic                     dac_valid,
    output logic                     locked,
    output logic                     sat_hi,
    output logic                     sat_lo
);

  localparam int GAIN_FRAC = 16;
  localparam int ACC_FRAC  = GAIN_FRAC + RATE_SHIFT;
  localparam int EW        = $clog2(PHASE_CLAMP_NS + 1) + 1;
  localparam int PW        = EW + 17;
  localparam int ACC_W     = 34 + RATE_SHIFT;
  localparam int SUM_W     = ((ACC_W > PW) ? ACC_W : PW) + 2;
  localparam int RAW_W     = ((EW + 4) > 20) ? (EW + 4) : 20;
  localparam int LOCK_W    = (LOCK_COUNT < 2) ? 1 : $clog2(LOCK_COUNT + 1);
  localparam int BLANK_W   = (P_BLANK_UPDATES < 2) ? 1 : $clog2(P_BLANK_UPDATES + 1);

  localparam logic signed [31:0] CLAMP_S  = PHASE_CLAMP_NS;
  localparam logic signed [31:0] LOCK_S   = LOCK_THRESH_NS;
  localparam logic signed [31:0] UNLOCK_S = UNLOCK_THRESH_NS;

  localparam logic signed [SUM_W-1:0] SUM_ONE  = {{(SUM_W-1){1'b0}}, 1'b1};
  localparam logic signed [SUM_W-1:0] SUM_ZERO = {SUM_W{1'b0}};
  localparam logic signed [SUM_W-1:0] INT_LIM  = SUM_ONE <<< (15 + ACC_FRAC);
  localparam logic signed [RAW_W-1:0] RAW_ONE  = {{(RAW_W-1){1'b0}}, 1'b1};
  localparam logic signed [RAW_W-1:0] RAW_ZERO = {RAW_W{1'b0}};
  localparam logic signed [RAW_W-1:0] DAC_MID  = RAW_ONE <<< 15;
  localparam logic signed [RAW_W-1:0] DAC_HI   = (RAW_ONE <<< 16) - RAW_ONE;

  localparam logic [LOCK_W-1:0]  LOCK_MAX   = LOCK_W'(LOCK_COUNT);
  localparam logic [LOCK_W-1:0]  LOCK_THR   = LOCK_W'(LOCK_COUNT - 1);
  localparam logic [BLANK_W-1:0] BLANK_LOAD = BLANK_W'(P_BLANK_UPDATES);

  logic signed [ACC_W-1:0] acc_q;
  logic [15:0]             dac_q;
  logic                    dac_valid_q, locked_q, sat_hi_q, sat_lo_q;
  logic [LOCK_W-1:0]       lock_cnt_q;
  logic [BLANK_W-1:0]      blank_cnt_q;

  assign dac_code  = dac_q;
  assign dac_valid = dac_valid_q;
  assign locked    = locked_q;
  assign sat_hi    = sat_hi_q;
  assign sat_lo    = sat_lo_q;

  logic signed [31:0] e_clamp_s, err32;
  always_comb begin
    if (phase_err_ns > CLAMP_S)       e_clamp_s = CLAMP_S;
    else if (phase_err_ns < -CLAMP_S) e_clamp_s = -CLAMP_S;
    else                              e_clamp_s = phase_err_ns;
  end
  assign err32 = -e_clamp_s;

  logic signed [EW-1:0] err_s;
  assign err_s = err32[EW-1:0];

  logic signed [PW-1:0] kp_s, ki_s, p_prod, i_prod;
  assign kp_s   = {{(PW-17){1'b0}}, {1'b0, kp_q}};
  assign ki_s   = {{(PW-17){1'b0}}, {1'b0, ki_q}};
  assign p_prod = err_s * kp_s;
  assign i_prod = err_s * ki_s;

  logic blank_active;
  assign blank_active = (blank_cnt_q != {BLANK_W{1'b0}}) || gm_switch_pulse;

  logic signed [PW-1:0]    p_shift;
  logic signed [ACC_W-1:0] i_shift;
  assign p_shift = p_prod >>> GAIN_FRAC;
  assign i_shift = acc_q >>> ACC_FRAC;

  logic signed [RAW_W-1:0] p_lsb, i_lsb, dac_raw;
  assign p_lsb   = blank_active ? RAW_ZERO : p_shift[RAW_W-1:0];
  assign i_lsb   = i_shift[RAW_W-1:0];
  assign dac_raw = DAC_MID + p_lsb + i_lsb;

  logic sat_hi_c, sat_lo_c, integ_en;
  assign sat_hi_c = (dac_raw > DAC_HI);
  assign sat_lo_c = (dac_raw < RAW_ZERO);
  assign integ_en = !((sat_hi_c && (err32 > 32'sd0)) ||
                      (sat_lo_c && (err32 < 32'sd0)));

  logic signed [SUM_W-1:0] acc_ext, i_prod_ext, acc_sum, acc_next_s;
  assign acc_ext    = {{(SUM_W-ACC_W){acc_q[ACC_W-1]}}, acc_q};
  assign i_prod_ext = {{(SUM_W-PW){i_prod[PW-1]}}, i_prod};
  assign acc_sum    = acc_ext + (integ_en ? i_prod_ext : SUM_ZERO);
  always_comb begin
    if (acc_sum > INT_LIM)       acc_next_s = INT_LIM;
    else if (acc_sum < -INT_LIM) acc_next_s = -INT_LIM;
    else                         acc_next_s = acc_sum;
  end

  logic [15:0] dac_target;
  always_comb begin
    if (sat_hi_c)      dac_target = 16'hFFFF;
    else if (sat_lo_c) dac_target = 16'h0000;
    else               dac_target = dac_raw[15:0];
  end

  logic [17:0] up_lim, dn_lim;
  assign up_lim = {2'b00, dac_q} + {2'b00, max_step_lsb};
  assign dn_lim = ({2'b00, dac_q} > {2'b00, max_step_lsb}) ?
                  ({2'b00, dac_q} - {2'b00, max_step_lsb}) : 18'd0;

  logic [15:0] dac_next;
  always_comb begin
    dac_next = dac_target;
    if (max_step_lsb != 16'd0) begin
      if ({2'b00, dac_target} > up_lim)      dac_next = up_lim[15:0];
      else if ({2'b00, dac_target} < dn_lim) dac_next = dn_lim[15:0];
    end
  end

  logic lock_good, lock_bad;
  assign lock_good = (e_clamp_s < LOCK_S) && (e_clamp_s > -LOCK_S);
  assign lock_bad  = (e_clamp_s >= UNLOCK_S) || (e_clamp_s <= -UNLOCK_S);

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      dac_q       <= 16'h8000;
      acc_q       <= {ACC_W{1'b0}};
      lock_cnt_q  <= {LOCK_W{1'b0}};
      blank_cnt_q <= {BLANK_W{1'b0}};
      locked_q    <= 1'b0;
      sat_hi_q    <= 1'b0;
      sat_lo_q    <= 1'b0;
      dac_valid_q <= 1'b0;
    end else begin
      dac_valid_q <= 1'b0;
      if (!holdover_en) begin
        if (gm_switch_pulse) begin
          locked_q    <= 1'b0;
          lock_cnt_q  <= {LOCK_W{1'b0}};
          blank_cnt_q <= BLANK_LOAD;
        end
        if (sample_valid) begin
          dac_valid_q <= 1'b1;
          dac_q       <= dac_next;
          acc_q       <= acc_next_s[ACC_W-1:0];
          sat_hi_q    <= sat_hi_c;
          sat_lo_q    <= sat_lo_c;
          if ((blank_cnt_q != {BLANK_W{1'b0}}) && !gm_switch_pulse)
            blank_cnt_q <= blank_cnt_q - 1'b1;
          if (gm_switch_pulse) begin
            locked_q   <= 1'b0;
            lock_cnt_q <= {LOCK_W{1'b0}};
          end else if (lock_bad) begin
            locked_q   <= 1'b0;
            lock_cnt_q <= {LOCK_W{1'b0}};
          end else if (lock_good) begin
            if (lock_cnt_q < LOCK_MAX)  lock_cnt_q <= lock_cnt_q + 1'b1;
            if (lock_cnt_q >= LOCK_THR) locked_q   <= 1'b1;
          end else begin
            lock_cnt_q <= {LOCK_W{1'b0}};
          end
        end
      end
    end
  end

`ifdef FORMAL
`include "ptp_vcxo_pi_servo_formal.sv"
`endif

endmodule

`default_nettype wire
