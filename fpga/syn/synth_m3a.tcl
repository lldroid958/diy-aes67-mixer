# -----------------------------------------------------------------------------
# synth_m3a.tcl — non-GUI Vivado batch synthesis + implementation + STA for the
# M3A pilot top (m3a_pilot_top). Artix-7 targets:
#   xc7a100tfgg484-2  (Pareto folding/utilization proxy, docs/12 Sec.3)
#   xc7a200tsbg484-1  (Digilent Nexys Video sign-off part)
# M3A timing targets (spec/sections/e-verification-and-standards.md):
#   fmax >= 98.304 MHz (48 kHz)  /  147.456 MHz (96 kHz).
#
# Usage (repo root):
#   vivado -mode batch -source fpga/syn/synth_m3a.tcl \
#       -tclargs <PART> <FREQ_MHZ> [NUM_CHANNELS] [N_SRC] [N_DST] [RAMP] [MODE] [SEQ_BAND] [SEQ_MAC] [STRICT]
# Defaults: NUM_CHANNELS=4 N_SRC=4 N_DST=4 RAMP=(96@48k/192@96k) MODE=ooc SEQ_BAND=1 SEQ_MAC=1 STRICT=1
# MODE:
#   ooc   — out-of-context synth (no board pins), virtual clock on clk, full
#           opt/place/route (AMD-supported OOC implementation; IBUF re-enabled on
#           the clock port for legal placement). Default for BOTH parts.
#   board — xc7a200tsbg484-1 only: generates a small activity-proxy wrapper exposing
#           the nexys_video_gate_b1.xdc ports (clk100/rst_btn/sw/led/uart), reads the
#           ECO-001 XDC, and re-times clk100 to the requested M3A analysis period.
#           (The board oscillator is 100 MHz; the production Gate-B1 wrapper derives
#           98.304/147.456 MHz from the VCXO via MMCM — here we constrain the DSP clock
#           directly at the M3A target for the fmax question.)
# STRICT:
#   1 (default) — exit 1 if WNS < 0, WHS < 0, utilization > 80%, or DRC gate fails.
#   0           — exploration/Pareto sweep mode: report honestly and exit 0.
#
# RTL dependency audit:
#   biquad_cascade_5band.sv is a self-contained, verbatim transcription of
#   svf_tpt_band.sv's arithmetic (holds latency_samples = 1). svf_tpt_band.sv is
#   intentionally NOT instantiated or read here.
#
# Reports under build/syn/. ALL results are PENDING_MEASUREMENT until an actual run
# produces them (AGENTS Sec.2.1). This script fabricates NO numbers.
# -----------------------------------------------------------------------------

set script_dir [file dirname [file normalize [info script]]]
set root       [file normalize [file join $script_dir .. ..]]

# ---- args ----
set part      [lindex $argv 0]
set freq_mhz  [lindex $argv 1]
if {$part eq ""}     { set part xc7a100tfgg484-2 }
if {$freq_mhz eq ""} { set freq_mhz 98.304 }
set nc      [lindex $argv 2]; if {$nc eq ""}     { set nc 4 }
set nsrc    [lindex $argv 3]; if {$nsrc eq ""}   { set nsrc $nc }
set ndst    [lindex $argv 4]; if {$ndst eq ""}   { set ndst $nc }
set ramp    [lindex $argv 5]
set mode    [lindex $argv 6]; if {$mode eq ""}   { set mode ooc }
set seqb    [lindex $argv 7]; if {$seqb eq ""}   { set seqb 1 }
set seqm    [lindex $argv 8]; if {$seqm eq ""}   { set seqm 1 }
set strict  [lindex $argv 9]; if {$strict eq ""} { set strict 1 }

if {$part ni {xc7a100tfgg484-2 xc7a200tsbg484-1}} {
    puts stderr "ERROR: PART must be xc7a100tfgg484-2 or xc7a200tsbg484-1 (got $part)"
    exit 2
}
if {$freq_mhz ni {98.304 147.456}} {
    puts stderr "ERROR: FREQ_MHZ must be 98.304 (48 kHz) or 147.456 (96 kHz) (got $freq_mhz)"
    exit 2
}
if {$mode ni {ooc board}} {
    puts stderr "ERROR: MODE must be ooc or board (got $mode)"
    exit 2
}
if {$mode eq "board" && $part ne "xc7a200tsbg484-1"} {
    puts stderr "ERROR: MODE=board requires PART=xc7a200tsbg484-1 (Nexys Video XDC)"
    exit 2
}
if {$strict ni {0 1}} {
    puts stderr "ERROR: STRICT must be 0 or 1 (got $strict)"
    exit 2
}
set fs_hz [expr {$freq_mhz == 98.304 ? 48000 : 96000}]
if {$ramp eq ""} { set ramp [expr {$fs_hz == 48000 ? 96 : 192}] }
foreach {name val} [list nc $nc nsrc $nsrc ndst $ndst ramp $ramp seqb $seqb seqm $seqm] {
    if {![string is integer -strict $val] || $val < 1} {
        puts stderr "ERROR: $name must be a positive integer (got $val)"
        exit 2
    }
}
set period [expr {1000.0 / $freq_mhz}]

# ECO-001 D2 re-open trigger default ceilings (80%)
set max_lut_pct  80.0
set max_dsp_pct  80.0
set max_bram_pct 80.0
if {$part eq "xc7a100tfgg484-2"} {
    set avail_lut    63400.0
    set avail_dsp    240.0
    set avail_bram36 135.0
} else {
    # DS180 Table 1: 33,650 slices x 4 = 134,600 LUTs; DSP/BRAM per params/fpga_and_latency.yaml
    set avail_lut    134600.0
    set avail_dsp    740.0
    set avail_bram36 365.0
}

proc clog2_min1 {n} {
    if {$n <= 1} { return 1 }
    set bits 0
    set v [expr {$n - 1}]
    while {$v > 0} {
        incr bits
        set v [expr {$v >> 1}]
    }
    return $bits
}

proc parse_util_row {util_txt row_regex} {
    foreach line [split $util_txt "\n"] {
        if {[regexp $row_regex $line _ used avail pct]} {
            set used [string map {"," ""} [string trim $used]]
            set avail [string map {"," ""} [string trim $avail]]
            set pct [string trim $pct]
            if {[string is double -strict $used] && [string is double -strict $avail]} {
                return [list $used $avail $pct]
            }
        }
    }
    return {}
}

set outdir [file join $root build syn]
file mkdir $outdir
set tag "${part}_${freq_mhz}_${mode}_nc${nc}_ns${nsrc}_nd${ndst}_r${ramp}"

puts "=============================================================================="
puts "M3A synthesis: part=$part freq=${freq_mhz}MHz (period=${period}ns) fs=$fs_hz"
puts "  NUM_CHANNELS=$nc N_SRC=$nsrc N_DST=$ndst RAMP=$ramp SEQ_BAND=$seqb SEQ_MAC=$seqm MODE=$mode STRICT=$strict"
puts "  results: PENDING_MEASUREMENT until this run completes (AGENTS Sec.2.1)"
puts "=============================================================================="

# ---- sources ----
set rtl [file join $root fpga rtl]
foreach f {biquad_cascade_5band.sv compressor_core.sv tdm_crossbar_router.sv m3a_pilot_top.sv} {
    if {![file exists [file join $rtl $f]]} {
        puts stderr "ERROR: missing RTL: $f"
        exit 1
    }
}
if {![file exists [file join $rtl comp_luts.svh]]} {
    puts stderr "ERROR: missing fpga/rtl/comp_luts.svh — run: python3 fpga/sim/gen_comp_luts.py"
    exit 1
}
read_verilog -sv [file join $rtl biquad_cascade_5band.sv]
read_verilog -sv [file join $rtl compressor_core.sv]
read_verilog -sv [file join $rtl tdm_crossbar_router.sv]
read_verilog -sv [file join $rtl m3a_pilot_top.sv]
set_property include_dirs $rtl [current_fileset]

set top m3a_pilot_top
set generics [list NUM_CHANNELS=$nc N_SRC=$nsrc N_DST=$ndst FS_HZ=$fs_hz \
                   COEFF_FRAC=33 SEQ_CYCLES_PER_BAND=$seqb SEQ_CYCLES_PER_MAC=$seqm \
                   RAMP_SAMPLES=$ramp]

# ---- board mode: generate activity-proxy wrapper matching the ECO-001 XDC ports ----
if {$mode eq "board"} {
    set max_cd [expr {$nc > $ndst ? $nc : $ndst}]
    set cfgw [clog2_min1 $max_cd]
    set srcw [clog2_min1 $nsrc]
    set wrap [file join $outdir m3a_nexys_gate_b1_wrap.v]
    set fh [open $wrap w]
    puts $fh {// AUTO-GENERATED by synth_m3a.tcl — STA/utilization activity proxy ONLY.}
    puts $fh {// NOT the Gate-B1 pattern-RAM->DUT->capture-RAM wrapper (ECO-001). LFSR}
    puts $fh {// stimulus keeps every DSP input runtime (constant folding forbidden).}
    puts $fh {`default_nettype none}
    puts $fh "module m3a_nexys_gate_b1_wrap ("
    puts $fh {  input  wire clk100, input wire rst_btn, input wire [0:0] sw,}
    puts $fh {  output wire [7:0] led, output wire uart_txd, input wire uart_rxd);}
    puts $fh {  reg [31:0] lfsr; reg [15:0] cnt;}
    puts $fh {  wire rst = rst_btn;}
    puts $fh {  always @(posedge clk100) begin}
    puts $fh {    if (rst) begin lfsr <= 32'h12345678; cnt <= 16'd0; end}
    puts $fh {    else begin}
    puts $fh {      lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};}
    puts $fh {      cnt <= cnt + 16'd1;}
    puts $fh {    end}
    puts $fh {  end}
    puts $fh "  wire \[${nc}*24-1:0\] x_in;"
    puts $fh "  genvar c;"
    puts $fh "  generate for (c = 0; c < ${nc}; c = c + 1) begin : g_x"
    puts $fh {    assign x_in[c*24 +: 24] = lfsr[23:0] ^ (c * 32'h9E3779B9);}
    puts $fh {  end endgenerate}
    puts $fh {  wire x_valid = (cnt[1:0] == 2'd0);}
    puts $fh {  wire y_ready = sw[0] | cnt[0];}
    puts $fh {  wire cfg_we  = (cnt[3:0] == 4'd1);}
    puts $fh {  wire [1:0] cfg_block = cnt[5:4] % 2'd3;}
    puts $fh "  wire \[31:0\] cfg_wdata32 = lfsr;"
    puts $fh "  wire signed \[34:0\] cfg_wdata = \$signed(cfg_wdata32);"
    puts $fh {  wire cfg_commit = (cnt[7:0] == 8'd200);}
    puts $fh {  wire x_ready, y_valid, sat_any, sat_sticky;}
    puts $fh "  wire \[${ndst}*24-1:0\] y_out;"
    puts $fh "  wire \[${ndst}-1:0\] sat_flag;"
    puts $fh "  wire \[${nc}-1:0\] sat_strip;"
    puts $fh "  wire \[${nc}*25-1:0\] gr_meter;"
    puts $fh "  m3a_pilot_top #(.NUM_CHANNELS(${nc}), .N_SRC(${nsrc}), .N_DST(${ndst}),"
    puts $fh "      .FS_HZ(${fs_hz}), .COEFF_FRAC(33), .SEQ_CYCLES_PER_BAND(${seqb}),"
    puts $fh "      .SEQ_CYCLES_PER_MAC(${seqm}), .RAMP_SAMPLES(${ramp})) u_dut ("
    puts $fh {    .clk(clk100), .rst(rst), .x_in(x_in), .x_valid(x_valid), .x_ready(x_ready),}
    puts $fh {    .y_out(y_out), .y_valid(y_valid), .y_ready(y_ready),}
    puts $fh {    .sat_flag(sat_flag), .sat_strip(sat_strip), .sat_any(sat_any),}
    puts $fh {    .sat_sticky(sat_sticky), .sat_clear(1'b0), .gr_meter(gr_meter),}
    puts $fh "    .hard_mute(1'b0), .bypass_eq({${nc}{1'b0}}), .bypass_band({${nc}*5{1'b0}}),"
    puts $fh "    .bypass_comp({${nc}{1'b0}}), .cfg_we(cfg_we), .cfg_block(cfg_block),"
    puts $fh "    .cfg_chan(lfsr\[[expr {$cfgw - 1}]:0\]), .cfg_band(lfsr\[5:3\]), .cfg_src(lfsr\[[expr {8 + $srcw - 1}]:8\]),"
    puts $fh {    .cfg_addr(lfsr[11:9]), .cfg_wdata(cfg_wdata), .cfg_ftype(lfsr[14:12]),}
    puts $fh {    .cfg_det(lfsr[15]), .cfg_commit(cfg_commit));}
    puts $fh {  assign led = {sat_sticky, sat_any, |sat_flag, |sat_strip, y_valid, x_ready, lfsr[1:0]};}
    puts $fh {  assign uart_txd = uart_rxd;}
    puts $fh {endmodule}
    puts $fh {`default_nettype wire}
    close $fh
    read_verilog -sv $wrap
    set top m3a_nexys_gate_b1_wrap
}

# ---- synthesis ----
if {$mode eq "ooc"} {
    synth_design -top $top -part $part -mode out_of_context -generic {*}$generics
} else {
    synth_design -top $top -part $part -generic {*}$generics
}
write_checkpoint -force [file join $outdir ${tag}_synth.dcp]

# ---- constraints ----
if {$mode eq "ooc"} {
    # AMD-supported OOC implementation: clock port needs a buffer for legal placement.
    set_property IO_BUFFER_TYPE IBUF [get_ports clk]
    create_clock -name dsp_clk -period $period [get_ports clk]
} else {
    set xdc [file join $root fpga constraints nexys_video_gate_b1.xdc]
    if {![file exists $xdc]} {
        puts stderr "ERROR: missing $xdc"
        exit 1
    }
    read_xdc $xdc
    # Intentionally override the 10 ns board clk100 period with the M3A analysis period.
    create_clock -name clk100 -period $period [get_ports clk100]
}

# ---- implementation ----
opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force [file join $outdir ${tag}_routed.dcp]

# ---- reports ----
report_utilization -file [file join $outdir ${tag}_utilization.rpt]
report_utilization -hierarchical -file [file join $outdir ${tag}_utilization_hier.rpt]
report_timing_summary -delay_type min_max -report_unconstrained -check_timing_verbose \
    -max_paths 10 -file [file join $outdir ${tag}_timing.rpt]
report_clock_utilization -file [file join $outdir ${tag}_clocks.rpt]
report_clock_interaction -delay_type min_max -significant_digits 3 \
    -file [file join $outdir ${tag}_clock_interaction.rpt]
report_cdc -details -file [file join $outdir ${tag}_cdc.rpt]
report_drc -file [file join $outdir ${tag}_drc.rpt]

# ---- timing gates: WNS >= 0 ns AND WHS >= 0 ns ----
set fail_reasons {}
set wns "MISSING"
set whs "MISSING"
set timing_ok 1

set tp_max [get_timing_paths -delay_type max -max_paths 1 -nworst 1 -quiet]
if {[llength $tp_max] > 0} {
    set wns [get_property SLACK $tp_max]
    if {$wns < 0.0} {
        set timing_ok 0
        lappend fail_reasons "WNS=${wns}ns < 0"
    }
} else {
    set timing_ok 0
    lappend fail_reasons "WNS path missing/unconstrained"
}

set tp_min [get_timing_paths -delay_type min -max_paths 1 -nworst 1 -quiet]
if {[llength $tp_min] > 0} {
    set whs [get_property SLACK $tp_min]
    if {$whs < 0.0} {
        set timing_ok 0
        lappend fail_reasons "WHS=${whs}ns < 0"
    }
} else {
    set timing_ok 0
    lappend fail_reasons "WHS path missing/unconstrained"
}
set timing_verdict [expr {$timing_ok ? "PASS (WNS=$wns ns, WHS=$whs ns @ ${freq_mhz} MHz)" : "FAIL (WNS=$wns ns, WHS=$whs ns @ ${freq_mhz} MHz)"}]

# ---- utilization gates: Slice LUTs / DSP48E1 / BRAM36 <= 80% ----
set util_txt [report_utilization -return_string]
set lut_row  [parse_util_row $util_txt {^\|\s*Slice LUTs\*?\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]
set ff_row   [parse_util_row $util_txt {^\|\s*Slice Registers\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]
set bram_row [parse_util_row $util_txt {^\|\s*Block RAM Tile\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]
set dsp_row  [parse_util_row $util_txt {^\|\s*DSPs\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]

set util_ok 1
set lut_used "MISSING";  set lut_pct "MISSING"
set ff_used "MISSING"
set bram_used "MISSING"; set bram_pct "MISSING"
set dsp_used "MISSING";  set dsp_pct "MISSING"

if {[llength $lut_row] == 3} {
    set lut_used [lindex $lut_row 0]
    set lut_pct  [format "%.2f" [expr {100.0 * $lut_used / $avail_lut}]]
    if {$lut_pct > $max_lut_pct} {
        set util_ok 0
        lappend fail_reasons "LUT ${lut_pct}% > ${max_lut_pct}%"
    }
} else {
    set util_ok 0
    lappend fail_reasons "LUT utilization row unparseable"
}
if {[llength $ff_row] == 3} {
    set ff_used [lindex $ff_row 0]
} else {
    set util_ok 0
    lappend fail_reasons "FF utilization row unparseable"
}
if {[llength $bram_row] == 3} {
    set bram_used [lindex $bram_row 0]
    set bram_pct  [format "%.2f" [expr {100.0 * $bram_used / $avail_bram36}]]
    if {$bram_pct > $max_bram_pct} {
        set util_ok 0
        lappend fail_reasons "BRAM36 ${bram_pct}% > ${max_bram_pct}%"
    }
} else {
    set util_ok 0
    lappend fail_reasons "BRAM36 utilization row unparseable"
}
if {[llength $dsp_row] == 3} {
    set dsp_used [lindex $dsp_row 0]
    set dsp_pct  [format "%.2f" [expr {100.0 * $dsp_used / $avail_dsp}]]
    if {$dsp_pct > $max_dsp_pct} {
        set util_ok 0
        lappend fail_reasons "DSP48E1 ${dsp_pct}% > ${max_dsp_pct}%"
    }
} else {
    set util_ok 0
    lappend fail_reasons "DSP48E1 utilization row unparseable"
}
set util_verdict [expr {$util_ok ? "PASS" : "FAIL"}]

# ---- DRC gate ----
# In board mode fail on any Error or Critical Warning; in OOC mode (no package pins)
# fail on Error and report Critical Warning count honestly.
set drc_errors [llength [get_drc_violations -quiet -filter {SEVERITY == "Error"}]]
set drc_crit   [llength [get_drc_violations -quiet -filter {SEVERITY == "Critical Warning"}]]
set drc_ok     [expr {$mode eq "board" ? ($drc_errors == 0 && $drc_crit == 0) : ($drc_errors == 0)}]
if {!$drc_ok} {
    lappend fail_reasons "DRC errors=$drc_errors critical_warnings=$drc_crit (mode=$mode)"
}
set drc_verdict [expr {$drc_ok ? "PASS" : "FAIL"}]

set overall_ok [expr {$timing_ok && $util_ok && $drc_ok}]
set overall_verdict [expr {$overall_ok ? "PASS" : "FAIL ([join $fail_reasons {; }])"}]

set sf [open [file join $outdir ${tag}_summary.txt] w]
puts $sf "M3A synthesis summary (produced by an actual Vivado run; not fabricated)"
puts $sf "part=$part freq_mhz=$freq_mhz period_ns=$period fs_hz=$fs_hz mode=$mode strict=$strict"
puts $sf "NUM_CHANNELS=$nc N_SRC=$nsrc N_DST=$ndst RAMP=$ramp SEQ_BAND=$seqb SEQ_MAC=$seqm"
puts $sf "WNS_ns=$wns"
puts $sf "WHS_ns=$whs"
puts $sf "LUT=$lut_used"
puts $sf "LUT_PCT=$lut_pct"
puts $sf "FF=$ff_used"
puts $sf "DSP48E1=$dsp_used"
puts $sf "DSP_PCT=$dsp_pct"
puts $sf "BRAM36_EQ=$bram_used"
puts $sf "BRAM36_PCT=$bram_pct"
puts $sf "DRC_ERRORS=$drc_errors"
puts $sf "DRC_CRIT_WARNINGS=$drc_crit"
puts $sf "M3A_TIMING_GATE: $timing_verdict"
puts $sf "M3A_UTIL_GATE: $util_verdict"
puts $sf "M3A_DRC_GATE: $drc_verdict"
puts $sf "M3A_OVERALL_GATE: $overall_verdict"
close $sf

puts "M3A_TIMING_GATE: $timing_verdict"
puts "M3A_UTIL_GATE: $util_verdict (LUT=${lut_pct}% DSP=${dsp_pct}% BRAM36=${bram_pct}%)"
puts "M3A_DRC_GATE: $drc_verdict (errors=$drc_errors crit=$drc_crit)"
puts "M3A_OVERALL_GATE: $overall_verdict"
puts "Reports: $outdir/${tag}_*.rpt / _summary.txt"

if {$strict && !$overall_ok} {
    puts stderr "ERROR: M3A synthesis failed gates (strict=1): [join $fail_reasons {; }]"
    exit 1
}
exit 0
