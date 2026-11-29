# Out-of-context synthesis, place and route. Run from the repo root:
#   vivado -mode batch -source fpga/synth.tcl -tclargs smoke_counter rtl/smoke/smoke_counter.sv
# Arguments: top module, then source files (packages first).
if {[llength $argv] < 2} { error "usage: -tclargs <top> <file> ?<file> ...?" }
set top  [lindex $argv 0]
set part xc7a35ticsg324-1L
set out  build/vivado/$top
file mkdir $out

foreach f [lrange $argv 1 end] {
  if {[string match -nocase *.vhd $f] || [string match -nocase *.vhdl $f]} {
    read_vhdl -vhdl2008 $f
  } else {
    read_verilog -sv $f
  }
}
read_xdc -mode out_of_context fpga/clock.xdc

synth_design -top $top -part $part -mode out_of_context
opt_design
place_design
route_design

report_utilization    -file $out/utilization.rpt
report_timing_summary -file $out/timing.rpt
report_drc            -file $out/drc.rpt
report_methodology    -file $out/methodology.rpt
puts "Reports written to $out"
