# ============================================================================
# ooc_rev1.tcl -- how big is one Rev1 module, and does it make 96 MHz?
#
#   vivado -mode batch -nojournal -source fpga/vivado/ooc_rev1.tcl \
#          -tclargs <module> [PARAM:value ...]
#
# Takes one module on its own ("out of context": no pins, no pad buffers),
# synthesises, places and routes it on the board's part, and prints one line
#
#   OOC <module> lut=.. lutram=.. ff=.. bram36=.. dsp=.. wns=.. reg2reg=.. thru=.. whs=.. RESULT
#
# which is a row of docs/rev1/reports/size.md. RESULT is PASS only if there is
# no latch, no critical warning and no failing path at a flop.
#
# WHAT THE NUMBER MEANS
#   The clock is 96 MHz with the clock network's uncertainty but no board. A
#   path from a port to a flop, or from a flop to a port, is given half the
#   period, because in the real design the other half belongs to the module on
#   the far side. So a pass here says "leaves its neighbours half a period",
#   which is stricter than the final build and is the point of doing it early.
#   wns is the worst of all paths that touch a flop, reg2reg the worst inside.
#   thru is the worst path from a port straight to a port. Two halves leave it
#   nothing, so it is nearly always negative and only tells you where to look
#   once the neighbours are connected; it does not decide the result.
#
#   A module with no clk port (pure logic, such as crc32_byte) has nothing to
#   time here: only its size is reported, with "comb" for the slack.
#
# WHICH FILES
#   Every .sv under fpga/rtl/rev1 and fpga/rtl/rx, plus pattern_gen. Vivado
#   keeps only what the named top uses. A file that does not parse would stop
#   every other module from being checked, so files are first tried one by one
#   and a broken one is left out and named in the output.
#
# Reports: fpga/vivado/build/ooc/<module>/, with the worst paths by kind in
# in2reg.rpt, reg2reg.rpt, reg2out.rpt and thru.rpt
# ============================================================================

# A colon, not an equals sign: vivado.bat on Windows splits an argument at "=",
# and "CS_HOLD=2" would arrive as two words. Anything malformed stops the run,
# so a parameter can never be ignored without a word.
if {[llength $argv] < 1} { error "usage: -tclargs <module> \[PARAM:value ...\]" }
set top  [lindex $argv 0]
set gens {}
foreach a [lrange $argv 1 end] {
    if {![regexp {^([A-Za-z_]\w*)[:=](.+)$} $a - n v]} { error "bad parameter '$a', write PARAM:value" }
    lappend gens "$n=$v"
}
set root [file normalize [file join [file dirname [info script]] .. ..]]
set out  [file join $root fpga vivado build ooc $top]
file mkdir $out

set part   xc7s50csga324-2
set period 10.416667

set incdirs [list [file join $root fpga rtl rev1] [file join $root fpga rtl rx]]
set files   {}
foreach d {rev1 rx} {
    foreach f [lsort [glob -nocomplain [file join $root fpga rtl $d *.sv]]] { lappend files $f }
}
lappend files [file join $root fpga rtl gen pattern_gen.sv]

# A missing $readmemh file is only a warning by default. Make it fatal.
set_msg_config -id {Synth 8-4445} -new_severity ERROR
set_msg_config -id {Synth 8-2898} -new_severity ERROR

# The files the top needs, found by following instantiations from it. Reading
# only those keeps somebody else's half-written module out of this run.
array set src {}
foreach f $files {
    set fh [open $f r]; set text [read $fh]; close $fh
    regsub -all {//[^\n]*} $text {} text
    regsub -all {/\*.*?\*/} $text {} text
    foreach {- m} [regexp -all -inline {(?:^|\n)\s*module\s+([A-Za-z_][A-Za-z0-9_]*)} $text] {
        set src($m) $f
        set body($m) $text
    }
}
if {![info exists src($top)]} { error "no module '$top' under fpga/rtl" }
set need {}; set todo [list $top]; array set seen {}
while {[llength $todo]} {
    set m [lindex $todo 0]; set todo [lrange $todo 1 end]
    if {[info exists seen($m)]} continue
    set seen($m) 1
    if {[lsearch -exact $need $src($m)] < 0} { lappend need $src($m) }
    foreach other [array names src] {
        if {$other ne $m && [regexp "\\m$other\\M\\s*(#|\[A-Za-z_\])" $body($m)]} { lappend todo $other }
    }
}
foreach f $need { puts "OOC source $f"; read_verilog -sv $f }

# Clock and port budgets, applied during synthesis too.
set clocked [regexp "\\mmodule\\s+$top\\M\[^;\]*\\mclk\\M" $body($top)]
set xdc [file join $out ooc.xdc]
set fh [open $xdc w]
puts $fh "create_clock -name clk -period $period \[get_ports clk\]"
puts $fh "set_input_delay  -clock clk [expr {$period/2}] \[get_ports -filter {DIRECTION == IN && NAME != clk}\]"
puts $fh "set_output_delay -clock clk [expr {$period/2}] \[get_ports -filter {DIRECTION == OUT}\]"
puts $fh "set_property HD.CLK_SRC BUFGCTRL_X0Y0 \[get_ports clk\]"
close $fh
if {$clocked} { read_xdc -mode out_of_context $xdc }

set gargs {}
foreach g $gens { lappend gargs -generic $g }
synth_design -mode out_of_context -top $top -part $part -include_dirs $incdirs {*}$gargs

report_utilization -hierarchical -file [file join $out util_synth.rpt]
set latches [llength [all_latches -quiet]]
set crit    [get_msg_config -count -severity {CRITICAL WARNING}]

opt_design
place_design
phys_opt_design
route_design

report_utilization                   -file [file join $out util.rpt]
report_utilization -hierarchical     -file [file join $out util_hier.rpt]
report_timing_summary -max_paths 10  -file [file join $out timing.rpt]
report_methodology                   -file [file join $out methodology.rpt]
check_timing                         -file [file join $out check_timing.rpt]
set crit [get_msg_config -count -severity {CRITICAL WARNING}]

proc ncells {filter} { return [llength [get_cells -quiet -hierarchical -filter $filter]] }
set lut    [ncells {REF_NAME =~ LUT* && PRIMITIVE_LEVEL != MACRO}]
set lutram [ncells {PRIMITIVE_GROUP == DMEM && PRIMITIVE_LEVEL != MACRO}]
set ff     [ncells {PRIMITIVE_GROUP == FLOP_LATCH}]
set dsp    [ncells {REF_NAME == DSP48E1}]
set bram   [expr {[ncells {REF_NAME == RAMB36E1}] + 0.5*[ncells {REF_NAME == RAMB18E1}]}]
# The utilisation report counts LUTs after two small functions share one, so
# prefer its figure when it can be read.
set fh [open [file join $out util.rpt] r]; set urpt [read $fh]; close $fh
regexp {\|\s*Slice LUTs\*?\s*\|\s*(\d+)}     $urpt - lut
regexp {\|\s*LUT as Memory\s*\|\s*(\d+)}     $urpt - lutram
regexp {\|\s*Slice Registers\s*\|\s*(\d+)}   $urpt - ff

if {!$clocked} {
    set result [expr {$latches > 0 || $crit > 0 ? "FAIL" : "PASS"}]
    puts "OOC $top [join $gens ,] lut=$lut lutram=$lutram ff=$ff bram36=$bram dsp=$dsp wns=comb reg2reg=comb whs=comb latches=$latches critical=$crit $result"
    exit [expr {$result ne "PASS"}]
}
# Worst path that starts or ends at a flop. A path straight from a port to a port
# has no time left for any logic when each side may take half the period, so it
# cannot be judged here; it is printed as thru= and does not decide the result.
proc slack {args} {
    set p [get_timing_paths -quiet -delay_type max {*}$args]
    return [expr {[llength $p] ? [get_property SLACK [lindex $p 0]] : ""}]
}
set in  [get_ports -quiet -filter {DIRECTION == IN && NAME != clk}]
set o   [get_ports -quiet -filter {DIRECTION == OUT}]
set wns ""
foreach sl [list [slack -to [all_registers]] [slack -from [all_registers]]] {
    if {$sl ne "" && ($wns eq "" || $sl < $wns)} { set wns $sl }
}
set thru none
if {[llength $in] && [llength $o]} {
    set sl [slack -from $in -to $o]
    if {$sl ne ""} { set thru $sl }
    report_timing -quiet -delay_type max -max_paths 10 -from $in -to $o -file [file join $out thru.rpt]
}
report_timing -quiet -delay_type max -max_paths 5 -from [all_registers] -to [all_registers] -file [file join $out reg2reg.rpt]
if {[llength $in]} { report_timing -quiet -delay_type max -max_paths 10 -from $in -to [all_registers] -file [file join $out in2reg.rpt] }
if {[llength $o]}  { report_timing -quiet -delay_type max -max_paths 10 -from [all_registers] -to $o -file [file join $out reg2out.rpt] }
set whs [get_property SLACK [get_timing_paths -quiet -delay_type min]]
# The same, flop to flop only: what the module itself costs.
set reg [get_property SLACK [get_timing_paths -quiet -delay_type max -from [all_registers] -to [all_registers]]]

set result PASS
if {$latches > 0 || $crit > 0}                      { set result FAIL }
if {$wns ne "" && $wns < 0}                         { set result FAIL }
if {$whs ne "" && $whs < 0 && $reg ne ""} {
    # Hold from a port is an artefact of having no input buffer; only flop to
    # flop hold counts here.
    set hreg [get_property SLACK [get_timing_paths -quiet -delay_type min -from [all_registers] -to [all_registers]]]
    if {$hreg ne "" && $hreg < 0} { set result FAIL }
    set whs $hreg
}
puts "OOC $top [join $gens ,] lut=$lut lutram=$lutram ff=$ff bram36=$bram dsp=$dsp wns=$wns reg2reg=$reg thru=$thru whs=$whs latches=$latches critical=$crit $result"
if {$result ne "PASS"} { exit 1 }
