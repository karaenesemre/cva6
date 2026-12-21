# ==============================================================================
# Self-Contained Vivado Out-of-Context (OOC) Synthesis Script
# Target: Portable RVV 1.0 VLSU + Private Read-Only vL1D + 64 B WCB + AXI4
#
# Usage (batch):
#   vivado -mode batch -source synth_ooc.tcl
#   vivado -mode batch -source synth_ooc.tcl -tclargs xc7a100tcsg324-1 vlsu_ooc_top
#
# Usage (Vivado GUI Tcl Console):
#   source <path>/verif/synth_vivado_ooc/synth_ooc.tcl
# ==============================================================================

set script_dir [file normalize [file dirname [info script]]]
set rtl_dir    [file join $script_dir rtl]
set xdc_file   [file join $script_dir constraints vlsu_ooc.xdc]
set rpt_dir    [file join $script_dir reports]

# Default part & top (overridable via -tclargs <part> <top>)
set part "xc7k325tffg900-2"
set top  "vlsu_ooc_top"

if {[info exists argc] && $argc >= 1 && [lindex $argv 0] ne ""} {
    set part [lindex $argv 0]
}
if {[info exists argc] && $argc >= 2 && [lindex $argv 1] ne ""} {
    set top [lindex $argv 1]
}

puts "=============================================================================="
puts " Vivado OOC Synthesis Sandbox"
puts "   Script Dir : $script_dir"
puts "   Part       : $part"
puts "   Top Module : $top"
puts "=============================================================================="

# Clean in-memory project flow (works identically on Windows & Linux)
catch {close_design}
create_project -in_memory -part $part

# Read SystemVerilog sources in strict package-first compilation order
set sv_files [list \
    [file join $rtl_dir vlsu_if_pkg.sv] \
    [file join $rtl_dir vpu_pkg.sv] \
    [file join $rtl_dir vpu_vrf.sv] \
    [file join $rtl_dir vpu_valu_behav.sv] \
    [file join $rtl_dir vlsu_core.sv] \
    [file join $rtl_dir vpu_sequencer.sv] \
    [file join $rtl_dir vpu_portable_top.sv] \
    [file join $rtl_dir vlsu_vl1d_axi_adapter.sv] \
    [file join $rtl_dir vlsu_subsys_ooc_top.sv] \
    [file join $rtl_dir vlsu_ooc_top.sv] \
]

foreach f $sv_files {
    if {![file exists $f]} {
        error "Missing RTL file: $f"
    }
    puts "INFO: Reading SV file: $f"
    read_verilog -sv $f
}

if {![file exists $xdc_file]} {
    error "Missing constraint file: $xdc_file"
}
puts "INFO: Reading XDC file: $xdc_file"
read_xdc $xdc_file

# Out-of-Context synthesis
synth_design -top $top -part $part -mode out_of_context

# Create reports directory & generate signoff reports
file mkdir $rpt_dir

set rpt_util      [file join $rpt_dir utilization.rpt]
set rpt_util_hier [file join $rpt_dir utilization_hier.rpt]
set rpt_timing    [file join $rpt_dir timing_summary.rpt]
set rpt_latches   [file join $rpt_dir latches.rpt]
set rpt_drc       [file join $rpt_dir drc_methodology.rpt]

report_utilization -file $rpt_util
report_utilization -hierarchical -file $rpt_util_hier
report_timing_summary -delay_type max -report_unconstrained -check_timing_verbose -max_paths 10 -input_pins -file $rpt_timing

# Latch audit report
set latch_cells [all_latches]
set latch_cnt   [llength $latch_cells]
set fh [open $rpt_latches w]
puts $fh "=============================================================================="
puts $fh " Latch Audit Report ($top on $part)"
puts $fh "=============================================================================="
puts $fh "Total inferred latches: $latch_cnt"
if {$latch_cnt > 0} {
    puts $fh "\nInferred latch cell list:"
    foreach c $latch_cells {
        puts $fh "  $c"
    }
} else {
    puts $fh "PASS: Zero latches inferred."
}
close $fh

# DRC & Methodology report
report_drc -file $rpt_drc
report_methodology -append -file $rpt_drc

# ------------------------------------------------------------------------------
# Parse & Print Concise Signoff Summary to Stdout
# ------------------------------------------------------------------------------
set lut_cnt  [llength [get_cells -quiet -hier -filter {PRIMITIVE_GROUP == LUT}]]
set ff_cnt   [llength [get_cells -quiet -hier -filter {PRIMITIVE_SUBGROUP == flop}]]
set bram36   [llength [get_cells -quiet -hier -filter {PRIMITIVE_TYPE =~ BMEM.bram.RAMB36*}]]
set bram18   [llength [get_cells -quiet -hier -filter {PRIMITIVE_TYPE =~ BMEM.bram.RAMB18*}]]
set bram_eq  [expr {$bram36 + 0.5 * $bram18}]
set dsp_cnt  [llength [get_cells -quiet -hier -filter {PRIMITIVE_GROUP == MULT || PRIMITIVE_GROUP == ARITHM && PRIMITIVE_SUBGROUP == dsp}]]
if {$dsp_cnt == 0} {
    set dsp_cnt [llength [get_cells -quiet -hier -filter {REF_NAME =~ DSP48*}]]
}

set wns_str "N/A"
set fmax_str "N/A"
set timing_paths [get_timing_paths -quiet -max_paths 1 -setup]
if {[llength $timing_paths] > 0} {
    set wns [get_property SLACK [lindex $timing_paths 0]]
    if {$wns ne ""} {
        set wns_str [format "%.3f ns" $wns]
        set clk_period 20.000
        set eff_period [expr {$clk_period - $wns}]
        if {$eff_period > 0.0} {
            set fmax_str [format "%.2f MHz" [expr {1000.0 / $eff_period}]]
        }
    }
}

puts ""
puts "=============================================================================="
puts " VIVADO OOC SYNTHESIS SUMMARY"
puts "=============================================================================="
puts [format "  Part        : %s" $part]
puts [format "  Top         : %s" $top]
puts [format "  LUTs        : %d" $lut_cnt]
puts [format "  FFs         : %d" $ff_cnt]
puts [format "  BRAM (36Kb) : %.1f  (RAMB36=%d, RAMB18=%d)" $bram_eq $bram36 $bram18]
puts [format "  DSPs        : %d" $dsp_cnt]
puts [format "  Latches     : %d" $latch_cnt]
puts [format "  WNS (50 MHz): %s" $wns_str]
puts [format "  Est. Fmax   : %s" $fmax_str]
puts "  Reports     : $rpt_dir"
puts "=============================================================================="
