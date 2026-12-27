# ============================================================================
# xsim_rev1.tcl -- run the testbenches in Vivado's own simulator.
#
#   vivado -mode batch -nojournal -source fpga/vivado/xsim_rev1.tcl \
#          [-tclargs name ...]
#
# Why bother, when Icarus runs them all: the two simulators forgive different
# mistakes. Icarus accepts code Vivado will not synthesise, and orders some
# simultaneous events differently, so a testbench that passes in both is not
# leaning on one simulator's habits.
#
# There is no second list of tests to keep in step. The eight Arty-era
# testbenches are read out of fpga/sim/run_sim.sh and the Rev1 ones out of
# fpga/sim/rev1/*.f, the same places the Icarus runners use. With arguments,
# only testbenches whose name contains one of them are run. "post:" checks are
# run with the python on the PATH.
#
# WHY xelab IS GIVEN -O0
#   With its default optimisation, xelab 2025.2 miscompiles automatic tasks with
#   output arguments in two of the Arty-era testbenches: tb_ctrl_regs waits for
#   ever for a reply that did arrive, and tb_chain_arty_s7_25 reports "no match"
#   for samples that do match. The design's signals were right in both (the
#   reply was decoded from the wire, the samples read out of the monitor). With
#   -O0 both testbenches pass unchanged. It costs a little run time.
#
# One line per testbench: XSIM <name> PASS | FAIL | COMPILE-FAIL | TIMEOUT | POST-FAIL
# Logs: fpga/vivado/build/xsim/
# ============================================================================

set root [file normalize [file join [file dirname [info script]] .. ..]]
set out  [file join $root fpga vivado build xsim]
file mkdir $out
file mkdir [file join $root fpga sim rev1 build]
cd $root

proc slurp {f} { set h [open $f r]; set t [read $h]; close $h; return [string map {"\r" ""} $t] }
proc spit {f t} { set h [open $f w]; puts $h $t; close $h }

# tests: list of {name top files post-commands limit-seconds defparams}
set tests {}

set sh [slurp fpga/sim/run_sim.sh]
array set var {}
foreach {- n v} [regexp -all -inline {\n([A-Z_]+)="([^"]*)"} $sh] { set var($n) $v }
regsub -all {\\\n} $sh { } flat
foreach line [split $flat "\n"] {
    if {![regexp {^run_tb\s+([A-Za-z_]\w*)\s+(.*)$} $line - name rest]} continue
    foreach n [array names var] { set rest [string map [list "\$$n" $var($n)] $rest] }
    lappend tests [list $name $name [regexp -all -inline {\S+} $rest] {} 720 {}]
}
foreach mf [lsort [glob -nocomplain fpga/sim/rev1/*.f]] {
    set top ""; set files {}; set posts {}; set limit 600; set defs {}
    foreach line [split [slurp $mf] "\n"] {
        set line [string trim $line]
        if {$line eq "" || [string index $line 0] eq "#"} continue
        if {[regexp {^post:\s*(.*)$} $line - c]}          { lappend posts $c; continue }
        if {[regexp {^timeout:\s*(\d+)} $line - limit]}   { continue }
        if {[regexp {^arg:\s*(.*)$} $line - a]} {
            # Only Icarus's -P<top>.<PARAM>=<value> has a counterpart here.
            foreach {- p v} [regexp -all -inline -- {-P[^.\s]+\.([A-Za-z0-9_]+)=(\S+)} $a] {
                lappend defs -generic_top "$p=$v"
            }
            foreach {- d} [regexp -all -inline -- {-D(\S+)} $a] { lappend defs -d $d }
            continue
        }
        if {$top eq ""} { set top $line } else { lappend files $line }
    }
    # The Icarus limit, and a little more: with -O0 xsim is about as fast.
    lappend tests [list [file rootname [file tail $mf]] $top $files $posts [expr {$limit + 120}] $defs]
}

# Run a tool, keep its output, give up after a time limit.
proc run {log limit args} {
    global finished
    set lf [open $log a]
    puts $lf "\$ $args"
    if {[catch {open "|[list cmd /c {*}$args] 2>@1" r} ch]} {
        if {[catch {open "|[list {*}$args] 2>@1" r} ch]} { puts $lf $ch; close $lf; return start }
    }
    fconfigure $ch -blocking 0
    set finished ""
    fileevent $ch readable [list on_line $ch $lf]
    set timer [after [expr {$limit*1000}] {set finished timeout}]
    vwait finished
    after cancel $timer
    if {$finished eq "timeout"} {
        foreach p [pid $ch] { catch {exec taskkill /F /T /PID $p} }
        catch {close $ch}; close $lf
        return timeout
    }
    fconfigure $ch -blocking 1
    set rc [catch {close $ch}]
    close $lf
    return $rc
}
# xvlog and xelab take seconds. Once in a while one of them never comes back, on
# any testbench: so try three times. The one that hung can keep files of its library
# locked, and whoever touches the same modules then hangs too. So every testbench
# has a library of its own, and every try a new one.
proc compile {name log vlog elab} {
    global of
    foreach try {1 2 3} {
        set lib w${try}_$name
        spit $of.vlog "-work $lib $vlog"
        spit $of.elab "-L $lib [string map [list @LIB@ $lib] $elab]"
        set rc [run $log 90 xvlog -f $of.vlog]
        if {$rc eq "0"} { set rc [run $log 300 xelab -f $of.elab] }
        if {$rc ne "timeout"} break
        puts "XSIM note: compiling $name gave no answer, try $try of 3"
    }
    return $rc
}
proc on_line {ch lf} {
    global finished
    if {[gets $ch line] >= 0} { puts $lf $line } elseif {[eof $ch]} { set finished eof }
}

set n 0; set bad 0
foreach t $tests {
    lassign $t name top files posts limit defs
    if {[llength $argv]} {
        set want 0
        foreach a $argv { if {[string first $a $name] >= 0} { set want 1 } }
        if {!$want} continue
    }
    incr n
    set log [file join $out $name.log]
    spit $log "# $name"
    set t0 [clock seconds]
    set vdefs {}; set edefs {}
    foreach {k v} $defs { if {$k eq "-d"} { lappend vdefs -d $v } else { lappend edefs -generic_top $v } }
    set res PASS
    # Options go through a file: the tools are .bat files on Windows, and those
    # split an argument at an equals sign.
    set of [file join fpga vivado build xsim $name.opt]
    set vlog "-sv -nolog -i fpga/rtl/rev1 -i fpga/rtl/rx -i fpga/sim [join $vdefs { }]\n[join $files \n]"
    set elab "-nolog -O0 -debug off [join $edefs { }] @LIB@.$top -s snap_$name"
    spit $of.sim  "snap_$name -nolog -onfinish quit -onerror quit -runall\n--testplusarg \"outdir=fpga/sim/rev1/build\""
    if {[compile $name $log $vlog $elab] ne "0"} {
        set res COMPILE-FAIL
    } else {
        set rc [run $log $limit xsim -f $of.sim]
        set text [slurp $log]
        # xsim 2025.2 ignores $fatal(1) without a message: a bench can then go on
        # to print its pass line, so a FAIL line counts even when that is there.
        if {$rc eq "timeout"} { set res TIMEOUT
        } elseif {![regexp {ALL CHECKS PASSED} $text] ||
                  [regexp -line {^\s*(Fatal:|FATAL_ERROR|Error:|FAIL)} $text]} { set res FAIL
        } else {
            foreach p $posts {
                regsub {^python3 } $p {python } p
                if {[run $log 600 {*}$p] ne "0"} { set res POST-FAIL }
            }
        }
    }
    if {$res ne "PASS"} { incr bad }
    puts "XSIM $name $res [expr {[clock seconds]-$t0}]s"
}
foreach f [glob -nocomplain xsim.dir *.pb xsim.jou xsim_*.backup.jou *.wdb] { catch {file delete -force $f} }
puts "XSIM SUMMARY [expr {$n-$bad}]/$n passed"
if {$bad || $n == 0} { exit 1 }
