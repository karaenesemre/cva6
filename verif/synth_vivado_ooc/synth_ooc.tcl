# ==============================================================================
# Self-Contained Vivado Out-of-Context (OOC) Synthesis Script
# Target: Portable RVV 1.0 VLSU + Private Read-Only vL1D + 64 B WCB + AXI4
#
# Usage (batch):
#   vivado -mode batch -source synth_ooc.tcl
#   vivado -mode batch -source synth_ooc.tcl -tclargs xc7a200tfbg676-2 vlsu_ooc_top
#   vivado -mode batch -source synth_ooc.tcl -tclargs xc7a100tcsg324-1 vlsu_subsys_ooc_top 0   (without the prefetcher)
#   Default: xc7a100tcsg324-1, vlsu_subsys_ooc_top then standalone vlsu_core, PREFETCH=1
#
# Usage (Vivado GUI Tcl Console):
#   source <path>/verif/synth_vivado_ooc/synth_ooc.tcl
# ==============================================================================

set script_dir [file normalize [file dirname [info script]]]
set rtl_dir    [file join $script_dir rtl]
set xdc_file   [file join $script_dir constraints vlsu_ooc.xdc]
set rpt_dir    [file join $script_dir reports]

# Default part & tops (overridable via -tclargs <part> <top>[,<top>...])
set part "xc7a100tcsg324-1"
set tops [list vlsu_subsys_ooc_top vlsu_core]

if {[info exists argc] && $argc >= 1 && [lindex $argv 0] ne ""} {
    set part [lindex $argv 0]
}
if {[info exists argc] && $argc >= 2 && [lindex $argv 1] ne ""} {
    set tops [split [lindex $argv 1] ","]
}
# 1 = build the private vL1D with its next-line prefetcher (not for the vlsu_core top)
set prefetch 1
if {[info exists argc] && $argc >= 3 && [lindex $argv 2] ne ""} {
    set prefetch [lindex $argv 2]
}
set rpt_root $rpt_dir
set summary  [list]

foreach top $tops {
set rpt_dir [file join $rpt_root $top]

puts "=============================================================================="
puts " Vivado OOC Synthesis Sandbox"
puts "   Script Dir : $script_dir"
puts "   Part       : $part"
puts "   Top Module : $top"
puts "=============================================================================="

# Clean in-memory project flow (works identically on Windows & Linux)
catch {close_design}
catch {close_project}
create_project -in_memory -part $part

# Read SystemVerilog sources in strict package-first compilation order
set sv_files [list \
    [file join $rtl_dir vlsu_if_pkg.sv] \
    [file join $rtl_dir vpu_pkg.sv] \
    [file join $rtl_dir vpu_vrf.sv] \
    [file join $rtl_dir vpu_mul64.sv] \
    [file join $rtl_dir vpu_valu.sv] \
    [file join $rtl_dir vlsu_core.sv] \
    [file join $rtl_dir vpu_sequencer.sv] \
    [file join $rtl_dir vpu_portable_top.sv] \
    [file join $rtl_dir vl1d_wcb_core.sv] \
    [file join $rtl_dir vl1d_axi4_bridge.sv] \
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
set generics [expr {$top eq "vlsu_core" ? [list] : [list -generic PREFETCH=$prefetch]}]
synth_design -top $top -part $part -mode out_of_context -flatten_hierarchy rebuilt {*}$generics

# Create reports directory & generate signoff reports
file mkdir $rpt_dir
file delete -force [file join $rpt_dir timing_skid_paths.rpt]

set rpt_util      [file join $rpt_dir utilization.rpt]
set rpt_util_hier [file join $rpt_dir utilization_hier.rpt]
set rpt_timing    [file join $rpt_dir timing_summary.rpt]
set rpt_latches   [file join $rpt_dir latches.rpt]
set rpt_drc       [file join $rpt_dir drc_methodology.rpt]

report_utilization -file $rpt_util
report_utilization -hierarchical -file $rpt_util_hier
report_timing_summary -delay_type max -report_unconstrained -check_timing_verbose -max_paths 10 -input_pins -file $rpt_timing

# Phase 4A path groups: what the mem_req skid cut, and what the same-cycle store release added
set rpt_skid [file join $rpt_dir timing_skid_paths.rpt]
set skid_regs [get_cells -quiet -hier -filter {IS_SEQUENTIAL && NAME =~ *gen_req_skid*}]
if {[llength $skid_regs] > 0} {
    set core_regs [get_cells -quiet -hier -filter {IS_SEQUENTIAL && NAME =~ i_vlsu_core/*}]
    set adp_regs  [get_cells -quiet -hier -filter {IS_SEQUENTIAL && NAME =~ i_vlsu_vl1d_axi_adapter/* && NAME !~ *gen_req_skid*}]
    foreach {name from to} [list \
        "vlsu_core -> skid (mem_req forward path)"             $core_regs $skid_regs \
        "adapter -> skid (mem_rsp store release -> mem_req)"   $adp_regs  $skid_regs \
        "skid -> adapter (WCB / tag / MSHR lookup)"            $skid_regs $adp_regs \
        "skid -> vlsu_core (registered ready)"                 $skid_regs $core_regs] {
        set fh [open $rpt_skid a]; puts $fh "\n######## $name"; close $fh
        report_timing -quiet -from $from -to $to -delay_type max -max_paths 3 -nworst 1 -input_pins -append -file $rpt_skid
    }
}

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
set nfail [llength [get_timing_paths -quiet -setup -max_paths 100000 -nworst 1 -slack_lesser_than 0]]
puts [format "  WNS (50 MHz): %s" $wns_str]
puts [format "  Failing endp: %d" $nfail]
puts [format "  Est. Fmax   : %s" $fmax_str]
puts "  Reports     : $rpt_dir"
puts "=============================================================================="
lappend summary [format "%-22s LUT=%-6d FF=%-6d BRAM=%-4.1f DSP=%d latch=%d WNS=%s Fmax=%s failing=%d" \
    $top $lut_cnt $ff_cnt $bram_eq $dsp_cnt $latch_cnt $wns_str $fmax_str $nfail]
}

set fh [open [file join $rpt_root summary.txt] w]
puts $fh "part=$part period=20.000ns flatten_hierarchy=rebuilt"
foreach line $summary { puts $line; puts $fh $line }
close $fh
