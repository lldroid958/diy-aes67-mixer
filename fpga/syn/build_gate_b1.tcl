# -----------------------------------------------------------------------------
# build_gate_b1.tcl — non-GUI Vivado batch build of the Gate B1 hardware wrapper
# (gate_b1_m3a_wrapper) for the Digilent Nexys Video sign-off part xc7a200tsbg484-1.
# Uses fpga/constraints/nexys_video_gate_b1.xdc VERBATIM (clk100 @ 100 MHz).
# Flash: openFPGALoader -b nexysVideo build/syn_b1/gate_b1_m3a.bit
#
# Usage (repo root):
#   vivado -mode batch -source fpga/syn/build_gate_b1.tcl \
#       -tclargs [nc] [nsrc] [ndst] [depth] [fs] [ramp] [seqb] [seqm] \
#                [max_lut_pct] [max_dsp_pct] [max_bram_pct]
#
# RTL dependency audit:
#   biquad_cascade_5band.sv is a self-contained, verbatim transcription of
#   svf_tpt_band.sv's arithmetic (time-multiplexed over 5 bands to hold
#   latency_samples = 1). svf_tpt_band.sv is intentionally NOT instantiated or
#   read here (matching fpga/sim/targets/gate_b1_wrapper.mk).
# -----------------------------------------------------------------------------

set script_dir [file dirname [file normalize [info script]]]
set root       [file normalize [file join $script_dir .. ..]]

set part xc7a200tsbg484-1
set nc           [lindex $argv 0];  if {$nc eq ""}           { set nc 4 }
set nsrc         [lindex $argv 1];  if {$nsrc eq ""}         { set nsrc $nc }
set ndst         [lindex $argv 2];  if {$ndst eq ""}         { set ndst $nc }
set depth        [lindex $argv 3];  if {$depth eq ""}        { set depth 256 }
set fs           [lindex $argv 4];  if {$fs eq ""}           { set fs 48000 }
set ramp         [lindex $argv 5];  if {$ramp eq ""}         { set ramp [expr {$fs == 48000 ? 96 : 192}] }
set seqb         [lindex $argv 6];  if {$seqb eq ""}         { set seqb 1 }
set seqm         [lindex $argv 7];  if {$seqm eq ""}         { set seqm 1 }
# ECO-001 D2 re-open trigger default ceiling: 80% utilization
set max_lut_pct  [lindex $argv 8];  if {$max_lut_pct eq ""}  { set max_lut_pct 80.0 }
set max_dsp_pct  [lindex $argv 9];  if {$max_dsp_pct eq ""}  { set max_dsp_pct 80.0 }
set max_bram_pct [lindex $argv 10]; if {$max_bram_pct eq ""} { set max_bram_pct 80.0 }

if {$fs ni {48000 96000}} {
    puts stderr "ERROR: FS_HZ must be 48000 or 96000 (got $fs)"
    exit 2
}
foreach {name val} [list nc $nc nsrc $nsrc ndst $ndst depth $depth ramp $ramp seqb $seqb seqm $seqm] {
    if {![string is integer -strict $val] || $val < 1} {
        puts stderr "ERROR: $name must be a positive integer (got $val)"
        exit 2
    }
}
foreach {name val} [list max_lut_pct $max_lut_pct max_dsp_pct $max_dsp_pct max_bram_pct $max_bram_pct] {
    if {![string is double -strict $val] || $val <= 0.0 || $val > 100.0} {
        puts stderr "ERROR: $name must be in (0, 100] (got $val)"
        exit 2
    }
}

# XC7A200T device ceilings (DS180 Table 1: 33,650 slices x 4 = 134,600 LUTs;
# DSP48E1 = 740 and BRAM36 = 365 match params/fpga_and_latency.yaml).
set avail_lut    134600.0
set avail_dsp    740.0
set avail_bram36 365.0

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

set outdir [file join $root build syn_b1]
file mkdir $outdir

set rtl [file join $root fpga rtl]
set rtl_sources {
    biquad_cascade_5band.sv
    compressor_core.sv
    tdm_crossbar_router.sv
    m3a_pilot_top.sv
    gate_b1_uart_trx.sv
    gate_b1_m3a_wrapper.sv
}
foreach f $rtl_sources {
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
read_verilog -sv [file join $rtl gate_b1_uart_trx.sv]
read_verilog -sv [file join $rtl gate_b1_m3a_wrapper.sv]
set_property include_dirs $rtl [current_fileset]

set top gate_b1_m3a_wrapper
set generics [list NUM_CHANNELS=$nc N_SRC=$nsrc N_DST=$ndst DEPTH=$depth FS_HZ=$fs \
                   COEFF_FRAC=33 SEQ_CYCLES_PER_BAND=$seqb SEQ_CYCLES_PER_MAC=$seqm \
                   RAMP_SAMPLES=$ramp CLK_HZ=100000000 BAUD=115200 CLK_DIV_OVERRIDE=0 \
                   RST_BTN_ACTIVE_HIGH=1]

synth_design -top $top -part $part -generic {*}$generics
write_checkpoint -force [file join $outdir gate_b1_synth.dcp]

set xdc [file join $root fpga constraints nexys_video_gate_b1.xdc]
if {![file exists $xdc]} {
    puts stderr "ERROR: missing $xdc"
    exit 1
}
read_xdc $xdc

opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force [file join $outdir gate_b1_routed.dcp]

# ---- reports (always generated before gating / bitstream emission) ----
report_utilization -file [file join $outdir gate_b1_utilization.rpt]
report_utilization -hierarchical -file [file join $outdir gate_b1_utilization_hier.rpt]
report_timing_summary -delay_type min_max -report_unconstrained -check_timing_verbose \
    -max_paths 10 -file [file join $outdir gate_b1_timing.rpt]
report_clock_utilization -file [file join $outdir gate_b1_clocks.rpt]
report_clock_interaction -delay_type min_max -significant_digits 3 \
    -file [file join $outdir gate_b1_clock_interaction.rpt]
report_cdc -details -file [file join $outdir gate_b1_cdc.rpt]
report_drc -file [file join $outdir gate_b1_drc.rpt]

# ---- timing gates: WNS >= 0 ns AND WHS >= 0 ns @ 100 MHz ----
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

set timing_verdict [expr {$timing_ok ? "PASS (WNS=$wns ns, WHS=$whs ns @ 100 MHz)" : "FAIL (WNS=$wns ns, WHS=$whs ns @ 100 MHz)"}]

# ---- utilization gates: Slice LUTs / DSP48E1 / BRAM36 <= ceiling ----
set util_txt [report_utilization -return_string]
set lut_row  [parse_util_row $util_txt {^\|\s*Slice LUTs\*?\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]
set ff_row   [parse_util_row $util_txt {^\|\s*Slice Registers\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]
set bram_row [parse_util_row $util_txt {^\|\s*Block RAM Tile\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]
set dsp_row  [parse_util_row $util_txt {^\|\s*DSPs\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]

set util_ok 1
set lut_used "MISSING";    set lut_pct "MISSING"
set ff_used "MISSING"
set bram_used "MISSING";   set bram_pct "MISSING"
set dsp_used "MISSING";    set dsp_pct "MISSING"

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

# ---- DRC gate: zero Errors and zero Critical Warnings ----
set drc_errors [llength [get_drc_violations -quiet -filter {SEVERITY == "Error"}]]
set drc_crit   [llength [get_drc_violations -quiet -filter {SEVERITY == "Critical Warning"}]]
set drc_ok     [expr {$drc_errors == 0 && $drc_crit == 0}]
if {!$drc_ok} {
    lappend fail_reasons "DRC errors=$drc_errors critical_warnings=$drc_crit"
}
set drc_verdict [expr {$drc_ok ? "PASS" : "FAIL"}]

set overall_ok [expr {$timing_ok && $util_ok && $drc_ok}]
set overall_verdict [expr {$overall_ok ? "PASS" : "FAIL ([join $fail_reasons {; }])"}]

# Emit bitstream ONLY when timing, utilization, and DRC all pass.
if {$overall_ok} {
    set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
    write_bitstream -force [file join $outdir gate_b1_m3a.bit]
}

set sf [open [file join $outdir gate_b1_summary.txt] w]
puts $sf "Gate B1 build summary"
puts $sf "part=$part top=$top nc=$nc nsrc=$nsrc ndst=$ndst depth=$depth fs=$fs ramp=$ramp"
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
puts $sf "GATE_B1_TIMING: $timing_verdict"
puts $sf "GATE_B1_UTIL: $util_verdict"
puts $sf "GATE_B1_DRC: $drc_verdict"
puts $sf "GATE_B1_OVERALL: $overall_verdict"
puts $sf "Flash: openFPGALoader -b nexysVideo build/syn_b1/gate_b1_m3a.bit"
close $sf

puts "GATE_B1_TIMING: $timing_verdict"
puts "GATE_B1_UTIL: $util_verdict (LUT=${lut_pct}% DSP=${dsp_pct}% BRAM36=${bram_pct}%)"
puts "GATE_B1_DRC: $drc_verdict (errors=$drc_errors crit=$drc_crit)"
puts "GATE_B1_OVERALL: $overall_verdict"

if {!$overall_ok} {
    puts stderr "ERROR: Gate B1 build failed sign-off gates — bitstream not emitted: [join $fail_reasons {; }]"
    exit 1
}
exit 0
