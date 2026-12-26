# ============================================================================
# power_rev1.tcl -- the board's power with switching activity from a simulation.
#
#   vivado -mode batch -nojournal -source fpga/vivado/power_rev1.tcl \
#          [-tclargs test:<manifest> scope:<path> from_us:<n> len_us:<n> tag:<name>]
#
# build_rev1.tcl also reports power, but there Vivado guesses how often each
# signal switches. This script records it instead: it runs a testbench of the
# board top in Vivado's simulator, notes every signal's activity during a window
# in which the board does its normal work, and applies that to the routed design.
#
# FIRST RUN  build_rev1.tcl                 (leaves build/rev1/routed.dcp)
#       and  xsim_rev1.tcl -tclargs <test>  (leaves the list of files to compile)
#
# The defaults are the board top's own testbench. scope is the instance of
# hdemg_rev1_top in it. from_us and len_us are simulated microseconds; choose a
# window in which the headstage, the ESP bus and whatever else should count are
# all running. The script prints how often some pins moved, so a window that
# missed the action is easy to see.
#
# WHAT THE RESULT COVERS
#   Signals are matched by name, and synthesis renames or removes some. Vivado
#   prints how many it matched and estimates the rest from those. The LVDS pads,
#   the clock generator and the leakage hardly depend on activity at all.
#
# Output: fpga/vivado/build/rev1/power_sim_<tag>_{typ,max}.rpt and lines
# "REV1 POWER ...".
# ============================================================================

set root [file normalize [file join [file dirname [info script]] .. ..]]
cd $root
array set opt {test tb_rev1_top scope /tb_rev1_top/dut from_us 6000 len_us 1000 tag top}
foreach a $argv {
    # a colon, not an equals sign: vivado.bat splits an argument at "="
    if {![regexp {^(test|scope|from_us|len_us|tag)[:=](.+)$} $a - n v]} { error "bad argument '$a'" }
    set opt($n) $v
}
set xs  fpga/vivado/build/xsim
set out fpga/vivado/build/rev1
set dcp $out/routed.dcp
if {![file exists $dcp]}                    { error "no $dcp: run build_rev1.tcl first" }
if {![file exists $xs/$opt(test).opt.elab]} { error "run xsim_rev1.tcl -tclargs $opt(test) first" }

proc slurp {f} { set h [open $f r]; set t [read $h]; close $h; return $t }
proc spit {f t} { set h [open $f w]; puts $h $t; close $h }
proc tool {args} {
    puts "REV1 POWER run: $args"
    if {[catch {exec cmd /c {*}$args 2>@1} txt] && [catch {exec {*}$args 2>@1} txt]} {
        puts $txt; error "[lindex $args 0] failed"
    }
    return $txt
}

set saif $out/power_sim_$opt(tag).saif
file delete -force $saif
set elab [slurp $xs/$opt(test).opt.elab]
# recording needs the signals to be visible to the simulator
regsub -- {-debug off} $elab {-debug typical} elab
regsub -- {-s snap_\S+} $elab {-s snap_power} elab
spit $xs/power.opt.elab $elab
spit $xs/power.tcl "run $opt(from_us) us
open_saif $saif
log_saif \[get_objects -r -filter {type == signal || type == in_port || type == out_port || type == inout_port} $opt(scope)/*\]
run $opt(len_us) us
close_saif
quit"
spit $xs/power.opt.sim "snap_power -nolog -onfinish quit -onerror quit\n--tclbatch $xs/power.tcl\n--testplusarg \"outdir=fpga/sim/rev1/build\""

tool xvlog -f $xs/$opt(test).opt.vlog
tool xelab -f $xs/power.opt.elab
puts [string range [tool xsim -f $xs/power.opt.sim] end-1500 end]
if {![file exists $saif]} { error "the simulation wrote no activity file" }

# How often did the pins move? TC is the number of changes in the window.
set txt [slurp $saif]
foreach p {clk_100m core_spi_sclk afe_sclk_p qspi_sclk buf_clk sd_clk sens_sclk uart_tx} {
    if {[regexp "\\(${p}(?:\\\\\\\[0\\\\\\\])?\\s*\\(T0 \\d+\\)\\s*\\(T1 \\d+\\)\[^\\n\]*?\\(TC (\\d+)\\)" $txt - tc]} {
        puts [format "REV1 POWER activity %-14s %8d changes in %d us" $p $tc $opt(len_us)]
    }
}

open_checkpoint $dcp
read_saif -strip_path [string trimleft $opt(scope) /] -out_file $out/power_sim_$opt(tag)_unmatched.txt $saif
report_power -file $out/power_sim_$opt(tag)_typ.rpt
set_operating_conditions -grade industrial -process maximum -junction_temp 100
report_power -file $out/power_sim_$opt(tag)_max.rpt
foreach f {typ max} {
    foreach l [split [slurp $out/power_sim_$opt(tag)_$f.rpt] "\n"] {
        if {[regexp {^\|\s*(Total On-Chip Power \(W\)|Dynamic \(W\)|Device Static \(W\)|Confidence Level|Clocks|Slice Logic|Signals|Block RAM|MMCM|I/O|Vccint|Vccaux|Vccbram|Vcco33|Vcco25)\s*\|} $l]} {
            puts "REV1 POWER $f $l"
        }
    }
}
file delete -force $saif
