# -----------------------------------------------------------------------------
# synth_mixer_top.tcl — non-GUI Vivado batch synthesis + implementation + STA
# for the Slice 3 unified Artix-7 top-level (mixer_fpga_top).
#
# Artix-7 production targets (GAP-02 / ECO-001 / params/fpga_and_latency.yaml):
#   xc7a100tfgg484-2  (default production device, -2 speed grade)
#   xc7a200tfbg484-2  (footprint-compatible upgrade if >80% LUT/BRAM/DSP or WNS<0)
#
# Timing & utilization gates:
#   fmax >= 98.304 MHz (48 kHz; 147.456 MHz optional for 96 kHz)
#   WNS >= 0 ns, WHS >= 0 ns
#   Slice LUTs <= 80%, Block RAM Tile (BRAM36) <= 80%, DSP48E1 <= 80%
#   DRC Errors == 0 (OOC mode reports Critical Warning count honestly)
#
# Usage (repo root):
#   vivado -mode batch -source fpga/syn/synth_mixer_top.tcl \
#       -tclargs [PART] [FREQ_MHZ] [STRICT] [M3A_NC] [AES67_NC] [AES67_SPP] [PCIE_NC] [LVDS_NC]
# Defaults: PART=xc7a100tfgg484-2 FREQ_MHZ=98.304 STRICT=1 M3A_NC=8 AES67_NC=8 AES67_SPP=48 PCIE_NC=32 LVDS_NC=8
#
# RTL dependency audit:
#   biquad_cascade_5band.sv is a self-contained transcription of svf_tpt_band.sv;
#   svf_tpt_band.sv, halfband_fir.sv, channel_meter_and_hit_det.sv, and
#   gate_b1_* are intentionally NOT instantiated or read here.
#
# Reports under build/syn/. ALL results are PENDING_MEASUREMENT until an actual
# Vivado run produces them (AGENTS.md Sec.2.1). This script fabricates NO numbers.
# -----------------------------------------------------------------------------

set script_dir [file dirname [file normalize [info script]]]
set root       [file normalize [file join $script_dir .. ..]]

# ---- args ----
set part      [lindex $argv 0]; if {$part eq ""}      { set part xc7a100tfgg484-2 }
set freq_mhz  [lindex $argv 1]; if {$freq_mhz eq ""}  { set freq_mhz 98.304 }
set strict    [lindex $argv 2]; if {$strict eq ""}    { set strict 1 }
set m3a_nc    [lindex $argv 3]; if {$m3a_nc eq ""}    { set m3a_nc 8 }
set aes67_nc  [lindex $argv 4]; if {$aes67_nc eq ""}  { set aes67_nc 8 }
set aes67_spp [lindex $argv 5]; if {$aes67_spp eq ""} { set aes67_spp 48 }
set pcie_nc   [lindex $argv 6]; if {$pcie_nc eq ""}   { set pcie_nc 32 }
set lvds_nc   [lindex $argv 7]; if {$lvds_nc eq ""}   { set lvds_nc 8 }

if {$part ni {xc7a100tfgg484-2 xc7a200tfbg484-2}} {
    puts stderr "ERROR: PART must be xc7a100tfgg484-2 or xc7a200tfbg484-2 (got $part)"
    exit 2
}
if {$freq_mhz ni {98.304 147.456}} {
    puts stderr "ERROR: FREQ_MHZ must be 98.304 (48 kHz) or 147.456 (96 kHz) (got $freq_mhz)"
    exit 2
}
if {$strict ni {0 1}} {
    puts stderr "ERROR: STRICT must be 0 or 1 (got $strict)"
    exit 2
}
foreach {name val} [list m3a_nc $m3a_nc aes67_nc $aes67_nc aes67_spp $aes67_spp pcie_nc $pcie_nc lvds_nc $lvds_nc] {
    if {![string is integer -strict $val] || $val < 1} {
        puts stderr "ERROR: $name must be a positive integer (got $val)"
        exit 2
    }
}

set fs_hz  [expr {$freq_mhz == 98.304 ? 48000 : 96000}]
set ramp   [expr {$fs_hz == 48000 ? 96 : 192}]
set period [expr {1000.0 / $freq_mhz}]

# GAP-02 / ECO-001 upgrade trigger ceilings (80%)
set max_lut_pct  80.0
set max_dsp_pct  80.0
set max_bram_pct 80.0
if {$part eq "xc7a100tfgg484-2"} {
    # params/fpga_and_latency.yaml xc7a100t_available
    set avail_lut    63400.0
    set avail_dsp    240.0
    set avail_bram36 135.0
} else {
    # DS180 Table 1 LUTs (134,600) + params/fpga_and_latency.yaml xc7a200t_available
    set avail_lut    134600.0
    set avail_dsp    740.0
    set avail_bram36 365.0
}

proc parse_util_row {util_txt row_regex} {
    foreach line [split $util_txt "\n"] {
        if {[regexp $row_regex $line _ used avail pct]} {
            set used  [string map {"," ""} [string trim $used]]
            set avail [string map {"," ""} [string trim $avail]]
            set pct   [string trim $pct]
            if {[string is double -strict $used] && [string is double -strict $avail]} {
                return [list $used $avail $pct]
            }
        }
    }
    return {}
}

set outdir [file join $root build syn]
file mkdir $outdir
set tag "mixer_top_${part}_${freq_mhz}_m${m3a_nc}_a${aes67_nc}x${aes67_spp}_p${pcie_nc}_l${lvds_nc}"

puts "=============================================================================="
puts "Slice 3 mixer_fpga_top synthesis: part=$part freq=${freq_mhz}MHz (period=${period}ns) fs=$fs_hz"
puts "  M3A_NC=$m3a_nc AES67=${aes67_nc}x${aes67_spp} PCIE_NC=$pcie_nc LVDS_NC=$lvds_nc STRICT=$strict"
puts "  results: PENDING_MEASUREMENT until this run completes (AGENTS.md Sec.2.1)"
puts "=============================================================================="

# ---- sources (exact transitive closure of mixer_fpga_top) ----
set rtl [file join $root fpga rtl]
if {![file exists [file join $rtl comp_luts.svh]]} {
    puts stderr "ERROR: missing fpga/rtl/comp_luts.svh — run: python3 fpga/sim/gen_comp_luts.py"
    exit 1
}

read_verilog -sv [file join $rtl biquad_cascade_5band.sv]
read_verilog -sv [file join $rtl compressor_core.sv]
read_verilog -sv [file join $rtl tdm_crossbar_router.sv]
read_verilog -sv [file join $rtl m3a_pilot_top.sv]
read_verilog -sv [file join $rtl tdm8_i2s_framer.sv]
read_verilog -sv [file join $rtl atomic_ctrl_regbank.sv]
read_verilog -sv [file join $rtl unit_failover_crossfader.sv]
read_verilog -sv [file join $rtl m3a_system_top.sv]
read_verilog -sv [file join $rtl spi_ctrl_bridge.sv]
read_verilog -sv [file join $rtl aes67_rtp_l24_engine.sv]
read_verilog -sv [file join $rtl ptp_hw_timestamper.sv]
read_verilog -sv [file join $rtl eth_switch_3port_ptp.sv]
read_verilog -sv [file join $rtl ptp_vcxo_pi_servo.sv]
read_verilog -sv [file join $rtl pcie_insert_wrapper.sv]
read_verilog -sv [file join $rtl pcie_xdma_shim.sv]
read_verilog -sv [file join $rtl lvds_expansion_link.sv]
read_verilog -sv [file join $rtl mixer_fpga_top.sv]
set_property include_dirs $rtl [current_fileset]

set top mixer_fpga_top
set generics [list \
    M3A_NUM_CHANNELS=$m3a_nc \
    FS_HZ=$fs_hz \
    M3A_RAMP_SAMPLES=$ramp \
    AES67_N_CH=$aes67_nc \
    AES67_SPP=$aes67_spp \
    PCIE_N_CH=$pcie_nc \
    LVDS_N_CH=$lvds_nc]

# ---- synthesis (out-of-context; board pins & hard IP wrappers separate) ----
synth_design -top $top -part $part -mode out_of_context -generic {*}$generics
write_checkpoint -force [file join $outdir ${tag}_synth.dcp]

# ---- constraints ----
set_property IO_BUFFER_TYPE IBUF [get_ports clk]
create_clock -name dsp_clk -period $period [get_ports clk]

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

# ---- timing gates: WNS >= 0 ns AND WHS >= 0 ns (fmax >= freq_mhz) ----
set fail_reasons {}
set wns "MISSING"
set whs "MISSING"
set fmax_est "MISSING"
set timing_ok 1

set tp_max [get_timing_paths -delay_type max -max_paths 1 -nworst 1 -quiet]
if {[llength $tp_max] > 0} {
    set wns [get_property SLACK $tp_max]
    set min_period [expr {$period - $wns}]
    if {$min_period > 0.0} {
        set fmax_est [format "%.3f" [expr {1000.0 / $min_period}]]
    }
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
set timing_verdict [expr {$timing_ok ? "PASS (WNS=$wns ns, WHS=$whs ns, fmax=${fmax_est} MHz >= ${freq_mhz} MHz)" : "FAIL (WNS=$wns ns, WHS=$whs ns, fmax=${fmax_est} MHz vs ${freq_mhz} MHz)"}]

# ---- GAP-02 utilization gates: Slice LUTs / BRAM36 / DSP48E1 <= 80% ----
set util_txt [report_utilization -return_string]
set lut_row  [parse_util_row $util_txt {^\|\s*Slice LUTs\*?\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]
set ff_row   [parse_util_row $util_txt {^\|\s*Slice Registers\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]
set bram_row [parse_util_row $util_txt {^\|\s*Block RAM Tile\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]
set dsp_row  [parse_util_row $util_txt {^\|\s*DSPs\s*\|\s*([0-9,.]+)\s*\|(?:[^|]*\|)+\s*([0-9,.]+)\s*\|\s*([0-9.<]+)\s*\|}]

set util_ok 1
set upgrade_trigger 0
set lut_used "MISSING";  set lut_pct "MISSING"
set ff_used "MISSING"
set bram_used "MISSING"; set bram_pct "MISSING"
set dsp_used "MISSING";  set dsp_pct "MISSING"

if {[llength $lut_row] == 3} {
    set lut_used [lindex $lut_row 0]
    set lut_pct  [format "%.2f" [expr {100.0 * $lut_used / $avail_lut}]]
    if {$lut_pct > $max_lut_pct} {
        set util_ok 0
        set upgrade_trigger 1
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
        set upgrade_trigger 1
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
        set upgrade_trigger 1
        lappend fail_reasons "DSP48E1 ${dsp_pct}% > ${max_dsp_pct}%"
    }
} else {
    set util_ok 0
    lappend fail_reasons "DSP48E1 utilization row unparseable"
}
if {!$timing_ok} {
    set upgrade_trigger 1
}
set util_verdict [expr {$util_ok ? "PASS" : "FAIL"}]

# ---- DRC gate (OOC mode fails on Error; reports Critical Warnings honestly) ----
set drc_errors [llength [get_drc_violations -quiet -filter {SEVERITY == "Error"}]]
set drc_crit   [llength [get_drc_violations -quiet -filter {SEVERITY == "Critical Warning"}]]
set drc_ok     [expr {$drc_errors == 0}]
if {!$drc_ok} {
    lappend fail_reasons "DRC errors=$drc_errors critical_warnings=$drc_crit"
}
set drc_verdict [expr {$drc_ok ? "PASS" : "FAIL"}]

set overall_ok [expr {$timing_ok && $util_ok && $drc_ok}]
set overall_verdict [expr {$overall_ok ? "PASS" : "FAIL ([join $fail_reasons {; }])"}]
set gap02_note [expr {$part eq "xc7a100tfgg484-2" && $upgrade_trigger ? "TRIGGER_XC7A200TFBG484" : "OK_IN_PART"}]

set sf [open [file join $outdir ${tag}_summary.txt] w]
puts $sf "Slice 3 mixer_fpga_top synthesis summary (actual Vivado run; not fabricated)"
puts $sf "part=$part freq_mhz=$freq_mhz period_ns=$period fs_hz=$fs_hz strict=$strict"
puts $sf "M3A_NC=$m3a_nc AES67_NC=$aes67_nc AES67_SPP=$aes67_spp PCIE_NC=$pcie_nc LVDS_NC=$lvds_nc"
puts $sf "WNS_ns=$wns"
puts $sf "WHS_ns=$whs"
puts $sf "FMAX_EST_MHz=$fmax_est"
puts $sf "LUT=$lut_used"
puts $sf "LUT_PCT=$lut_pct"
puts $sf "FF=$ff_used"
puts $sf "DSP48E1=$dsp_used"
puts $sf "DSP_PCT=$dsp_pct"
puts $sf "BRAM36_EQ=$bram_used"
puts $sf "BRAM36_PCT=$bram_pct"
puts $sf "DRC_ERRORS=$drc_errors"
puts $sf "DRC_CRIT_WARNINGS=$drc_crit"
puts $sf "GAP02_RECOMMENDATION=$gap02_note"
puts $sf "MIXER_TOP_TIMING_GATE: $timing_verdict"
puts $sf "MIXER_TOP_UTIL_GATE: $util_verdict"
puts $sf "MIXER_TOP_DRC_GATE: $drc_verdict"
puts $sf "MIXER_TOP_OVERALL_GATE: $overall_verdict"
close $sf

puts "MIXER_TOP_TIMING_GATE: $timing_verdict"
puts "MIXER_TOP_UTIL_GATE: $util_verdict (LUT=${lut_pct}% DSP=${dsp_pct}% BRAM36=${bram_pct}%)"
puts "MIXER_TOP_DRC_GATE: $drc_verdict (errors=$drc_errors crit=$drc_crit)"
puts "GAP02_RECOMMENDATION: $gap02_note"
puts "MIXER_TOP_OVERALL_GATE: $overall_verdict"
puts "Reports: $outdir/${tag}_*.rpt / _summary.txt"

if {$strict && !$overall_ok} {
    puts stderr "ERROR: mixer_fpga_top synthesis failed gates (strict=1): [join $fail_reasons {; }]"
    exit 1
}
exit 0
