# ==============================================================================
# Out-of-Context (OOC) Timing Constraints for vlsu_ooc_top
# Target frequency: 50 MHz (20.000 ns period)
# ==============================================================================

# Primary clock
create_clock -name clk_i -period 20.000 [get_ports clk_i]

# Conservative OOC boundary delays (3.0 ns max / 0.2 ns min on all non-clock I/O)
set ooc_inputs  [get_ports -filter {DIRECTION == IN && NAME != "clk_i"}]
set ooc_outputs [get_ports -filter {DIRECTION == OUT}]

set_input_delay  -clock [get_clocks clk_i] -max 3.000 $ooc_inputs
set_input_delay  -clock [get_clocks clk_i] -min 0.200 $ooc_inputs

set_output_delay -clock [get_clocks clk_i] -max 3.000 $ooc_outputs
set_output_delay -clock [get_clocks clk_i] -min 0.200 $ooc_outputs

# Async active-low reset input is false-pathed for OOC setup/hold analysis
set_false_path -from [get_ports rst_ni]
