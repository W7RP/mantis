# Out-of-context synthesis, place and route. Run from the repo root:
#   vivado -mode batch -source fpga/synth.tcl -tclargs smoke_counter rtl/smoke/smoke_counter.sv
#   vivado -mode batch -source fpga/synth.tcl -tclargs mantis_top fpga/mantis_top.f
# Arguments: top module, then source files (packages first). A .f argument is
# a file list, one path per line, read in order.
if {[llength $argv] < 2} { error "usage: -tclargs <top> <file|list.f> ?...?" }
set top  [lindex $argv 0]
set part xc7a35ticsg324-1L
set out  build/vivado/$top
file mkdir $out

set sources {}
foreach f [lrange $argv 1 end] {
  if {[string match -nocase *.f $f]} {
    set fh [open $f r]
    foreach line [split [read $fh] "\n"] {
      set line [string trim $line]
      if {$line ne "" && ![string match "#*" $line]} { lappend sources $line }
    }
    close $fh
  } else {
    lappend sources $f
  }
}

foreach f $sources {
  if {[string match -nocase *.vhd $f] || [string match -nocase *.vhdl $f]} {
    read_vhdl -vhdl2008 $f
  } else {
    read_verilog -sv $f
  }
}
read_xdc -mode out_of_context fpga/clock.xdc

synth_design -top $top -part $part -mode out_of_context
report_utilization -file $out/utilization_synth.rpt
opt_design
place_design
route_design

report_utilization                -file $out/utilization.rpt
report_utilization -hierarchical  -file $out/utilization_hier.rpt
report_timing_summary -max_paths 10 -file $out/timing.rpt
report_drc            -file $out/drc.rpt
report_methodology    -file $out/methodology.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "Summary $top: setup WNS $wns ns, hold WHS $whs ns"
puts "Reports written to $out"
