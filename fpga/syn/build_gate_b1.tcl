# -----------------------------------------------------------------------------
# build_gate_b1.tcl — non-GUI Vivado batch build of the Gate B1 hardware wrapper
# (gate_b1_m3a_wrapper) for the Digilent Nexys Video sign-off part xc7a200tsbg484-1.
# Uses fpga/constraints/nexys_video_gate_b1.xdc VERBATIM (clk100 @ 100 MHz).
# Flash: openFPGALoader -b nexysVideo build/syn_b1/gate_b1_m3a.bit
# -----------------------------------------------------------------------------

set script_dir [file dirname [file normalize [info script]]]
set root       [file normalize [file join $script_dir .. ..]]

set part xc7a200tsbg484-1
set nc    [lindex $argv 0]; if {$nc eq ""}    { set nc 4 }
set nsrc  [lindex $argv 1]; if {$nsrc eq ""}  { set nsrc $nc }
set ndst  [lindex $argv 2]; if {$ndst eq ""}  { set ndst $nc }
set depth [lindex $argv 3]; if {$depth eq ""} { set depth 256 }
set fs    [lindex $argv 4]; if {$fs eq ""}    { set fs 48000 }
set ramp  [lindex $argv 5]; if {$ramp eq ""}  { set ramp [expr {$fs == 48000 ? 96 : 192}] }
set seqb  [lindex $argv 6]; if {$seqb eq ""}  { set seqb 1 }
set seqm  [lindex $argv 7]; if {$seqm eq ""}  { set seqm 1 }

set outdir [file join $root build syn_b1]
file mkdir $outdir

set rtl [file join $root fpga rtl]
foreach f {biquad_cascade_5band.sv compressor_core.sv tdm_crossbar_router.sv
           m3a_pilot_top.sv gate_b1_uart_trx.sv gate_b1_m3a_wrapper.sv} {
    if {![file exists [file join $rtl $f]]} { error "missing RTL: $f" }
}
if {![file exists [file join $rtl comp_luts.svh]]} {
    error "missing fpga/rtl/comp_luts.svh — run: python3 fpga/sim/gen_comp_luts.py"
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
if {![file exists $xdc]} { error "missing $xdc" }
read_xdc $xdc

opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force [file join $outdir gate_b1_routed.dcp]

report_utilization -file [file join $outdir gate_b1_utilization.rpt]
report_utilization -hierarchical -file [file join $outdir gate_b1_utilization_hier.rpt]
report_timing_summary -delay_type min_max -report_unconstrained -check_timing_verbose \
    -max_paths 10 -file [file join $outdir gate_b1_timing.rpt]
report_clock_utilization -file [file join $outdir gate_b1_clocks.rpt]
report_drc -file [file join $outdir gate_b1_drc.rpt]

set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
write_bitstream -force [file join $outdir gate_b1_m3a.bit]

set wns "PENDING_MEASUREMENT"
set verdict "PENDING_MEASUREMENT"
set tp [get_timing_paths -delay_type max -max_paths 1 -nworst 1 -quiet]
if {[llength $tp] > 0} {
    set wns [get_property SLACK $tp]
    if {$wns >= 0} { set verdict "PASS (WNS=$wns ns @ 100 MHz)" } \
    else           { set verdict "FAIL (WNS=$wns ns @ 100 MHz)" }
}
set sf [open [file join $outdir gate_b1_summary.txt] w]
puts $sf "Gate B1 build summary"
puts $sf "part=$part top=$top nc=$nc nsrc=$nsrc ndst=$ndst depth=$depth fs=$fs ramp=$ramp"
puts $sf "WNS_ns=$wns"
puts $sf "GATE_B1_TIMING: $verdict"
puts $sf "Flash: openFPGALoader -b nexysVideo build/syn_b1/gate_b1_m3a.bit"
close $sf
puts "GATE_B1_TIMING: $verdict"
