# ============================================================================
# pincheck_rev1.tcl -- ask Vivado whether the Rev1 board's pin assignments are
# legal, before the board is routed.
#
#   vivado -mode batch -nojournal -source fpga/vivado/pincheck_rev1.tcl
#
# or `make pincheck-rev1` from the repo root. Takes a few minutes.
#
# It builds fpga/boards/hdemg_rev1_pincheck_top.sv (every board pin behind its
# real buffer type, all idle) against fpga/boards/hdemg_rev1_pins.xdc for the
# xc7s50csga324-2, and answers four questions:
#
#   1  NETLIST TABLE  Is every ball what the layout netlist says it is? Each
#                     row of hdemg_rev1_pinmap.csv is compared with Vivado's
#                     own package data: pin function name and bank.
#   2  CONSTRAINTS    Did every port get the ball and I/O standard asked for,
#                     with no port left over and none missing?
#   3  LVDS PAIRS     Is every _p/_n pair on the two halves of one true
#                     differential pair? A pair the board crosses (net _P on
#                     the N half) is fine if the pin map marks it inverted:
#                     the RTL then turns it round (afe_polarity.svh).
#   4  IMPLEMENTATION Do placement, routing, DRC and the bitstream checks
#                     accept it? This is where bank voltage conflicts, illegal
#                     standards, clock pin routing and configuration pin
#                     conflicts are caught.
#
# Everything lands in fpga/vivado/build/pincheck_rev1/:
#   pincheck_summary.txt   the verdict: PASS or FAIL per question, every
#                          failure, every DRC message, and a table of all pins
#   io.rpt drc.rpt ssn.rpt clocks.rpt util.rpt   Vivado's own reports
#   pincheck_rev1.dcp      open in the GUI (File > Checkpoint > Open) to see
#                          the package view and the I/O Ports table
#   pincheck_rev1.bit      harmless if loaded: every output idles
#
# The script exits non-zero if any question fails. A step that errors does not
# stop the run: the error text goes into the summary and the rest still runs
# as far as it can, because the first message Vivado gives is usually the one
# that names the bad pin.
#
# Timing is not checked. There is nothing here to time.
# ============================================================================

set root [file normalize [file join [file dirname [info script]] .. ..]]
set out  [file join $root fpga vivado build pincheck_rev1]
file mkdir $out

set part xc7s50csga324-2
set top  hdemg_rev1_pincheck_top

set fails    {}   ;# every failure, as "question: text"
set failed_q {}   ;# which questions have at least one failure
set notes    {}   ;# things worth reading that are not failures

proc fail {q msg} {
    global fails failed_q
    lappend fails "$q: $msg"
    if {[lsearch -exact $failed_q $q] < 0} { lappend failed_q $q }
    puts "PINCHECK FAIL  $q: $msg"
}
proc note {msg} {
    global notes
    lappend notes $msg
    puts "PINCHECK NOTE  $msg"
}

# ---------------------------------------------------------------------------
# The pin map: net, port, ball, pin_func, bank, iostandard, inverted. No
# quoted fields.
# ---------------------------------------------------------------------------
set rows {}
set fh [open [file join $root fpga boards hdemg_rev1_pinmap.csv] r]
gets $fh header
while {[gets $fh line] >= 0} {
    if {[string trim $line] eq ""} continue
    lappend rows [split $line ,]
}
close $fh
puts "PINCHECK [llength $rows] rows in the pin map"

# ---------------------------------------------------------------------------
# Synthesis. Without a netlist there are no ports to check, so this one is
# fatal -- but still leaves a summary behind.
# ---------------------------------------------------------------------------
set synth_ok 1
if {[catch {
    read_verilog -sv [file join $root fpga boards hdemg_rev1_pincheck_top.sv]
    read_xdc         [file join $root fpga boards hdemg_rev1_pins.xdc]
    synth_design -top $top -part $part -include_dirs [list [file join $root fpga rtl rev1]]
} err]} {
    set synth_ok 0
    fail IMPLEMENTATION "synthesis did not complete: $err"
}

# ---------------------------------------------------------------------------
# Questions 1-3, from the package data and the constrained ports.
# ---------------------------------------------------------------------------
set table {}       ;# one formatted line per pin, for the summary
set func_of  {}    ;# net -> Vivado's pin function, for the pair check
set n_ports  0

if {$synth_ok} {
    foreach r $rows {
        lassign $r net port ball want_func want_bank want_std
        set res "ok"

        # 1: the ball itself
        set pp [get_package_pins -quiet $ball]
        if {[llength $pp] == 0} {
            fail "NETLIST TABLE" "$net: ball $ball does not exist on $part"
            lappend table [format "%-24s %-16s %-4s %-32s %-3s %-9s %s" \
                               $net $port $ball "?" "?" $want_std "NO SUCH BALL"]
            continue
        }
        set func [get_property PIN_FUNC $pp]
        set bank [get_property BANK $pp]
        dict set func_of $net $func
        if {$func ne $want_func} {
            fail "NETLIST TABLE" "$net on $ball: the table says $want_func, Vivado says $func"
            set res "WRONG FUNCTION"
        }
        if {$bank eq ""} {
            note "$net on $ball: Vivado gives no bank number for this pin (table says $want_bank)"
        } elseif {$bank != $want_bank} {
            fail "NETLIST TABLE" "$net on $ball: the table says bank $want_bank, Vivado says bank $bank"
            set res "WRONG BANK"
        }

        # 2: the port, if this net is one
        if {$port ne ""} {
            incr n_ports
            set p [get_ports -quiet $port]
            if {[llength $p] != 1} {
                fail CONSTRAINTS "$net: port $port is not in the design"
                set res "NO PORT"
            } else {
                set got_pin [get_property PACKAGE_PIN $p]
                set got_std [get_property IOSTANDARD  $p]
                if {$got_pin ne $ball} {
                    fail CONSTRAINTS "$port: asked for $ball, has '$got_pin'"
                    set res "NOT PLACED"
                }
                if {$got_std ne $want_std} {
                    fail CONSTRAINTS "$port: asked for $want_std, has '$got_std'"
                    set res "WRONG STANDARD"
                }
            }
        }
        lappend table [format "%-24s %-16s %-4s %-32s %-3s %-9s %s" \
                           $net $port $ball $func $bank $want_std $res]
    }

    # 2, the other direction: a port the map does not know about.
    set all_ports [get_ports]
    if {[llength $all_ports] != $n_ports} {
        fail CONSTRAINTS "the design has [llength $all_ports] ports, the pin map has $n_ports"
    }
    foreach p $all_ports {
        if {[get_property PACKAGE_PIN $p] eq ""} {
            fail CONSTRAINTS "port [get_property NAME $p] has no ball assigned"
        }
    }

    # 3: every net ending _P has a partner ending _N on the same L-pair.
    # Pin functions look like IO_L11P_T1_SRCC_34: pair 11, P half, bank 34.
    set n_pairs 0
    foreach r $rows {
        lassign $r net port ball - - - inv
        if {![regexp {^(.*)_P$} $net -> stem]} continue
        incr n_pairs
        set nnet ${stem}_N
        if {![dict exists $func_of $net] || ![dict exists $func_of $nnet]} {
            fail "LVDS PAIRS" "$stem: one half is missing from the pin map"
            continue
        }
        set fp [dict get $func_of $net]
        set fn [dict get $func_of $nnet]
        set okp [regexp {^IO_L(\d+)([PN])_.*_(\d+)$} $fp -> lp hp bp]
        set okn [regexp {^IO_L(\d+)([PN])_.*_(\d+)$} $fn -> ln hn bn]
        if {!$okp || !$okn} {
            fail "LVDS PAIRS" "$stem: $fp / $fn are not both differential-capable pins"
        } elseif {$lp != $ln || $bp != $bn} {
            fail "LVDS PAIRS" "$stem: $fp and $fn are halves of different pairs"
        } elseif {$hp eq $hn} {
            fail "LVDS PAIRS" "$stem: $fp and $fn are the same half"
        } elseif {($hp eq "N") != ($inv eq "1")} {
            fail "LVDS PAIRS" "$stem: _P on $fp, _N on $fn, but the pin map says inverted = '$inv'"
        } elseif {$hp eq "N"} {
            note "$stem: plus and minus are crossed on the board, inverted in the RTL"
        }
    }
    puts "PINCHECK $n_pairs differential pairs checked"
}

# ---------------------------------------------------------------------------
# Question 4: implementation. Each step is tried even if an earlier one
# complained, until one makes the next impossible.
# ---------------------------------------------------------------------------
proc step {name script} {
    if {[catch {uplevel #0 $script} err]} {
        fail IMPLEMENTATION "$name: $err"
        return 0
    }
    return 1
}

set drc_lines {}
set impl_done 0
if {$synth_ok} {
    if {[step opt_design {opt_design}] && [step place_design {place_design}]} {
        if {[step route_design {route_design}]} { set impl_done 1 }
    }

    # Reports are worth having even after a failed step.
    catch {report_io                -file [file join $out io.rpt]}
    catch {report_clock_utilization -file [file join $out clocks.rpt]}
    catch {report_utilization       -file [file join $out util.rpt]}
    if {[catch {report_ssn -format TXT -file [file join $out ssn.rpt]}]} {
        catch {report_ssn -file [file join $out ssn.rpt]}
    }

    # DRC: the default deck, then the checks write_bitstream would run.
    foreach {deck file} {default drc.rpt bitstream_checks drc_bitstream.rpt} {
        if {[catch {report_drc -ruledecks $deck -file [file join $out $file]} err]} {
            note "report_drc -ruledecks $deck did not run: $err"
            continue
        }
        if {[catch {
            foreach v [get_drc_violations -quiet] {
                set sev  [get_property SEVERITY $v]
                set desc [string map {"\n" " "} [get_property DESCRIPTION $v]]
                lappend drc_lines "\[$deck\] $sev: [get_property NAME $v]: $desc"
                if {$sev eq "Error" || $sev eq "Critical Warning"} {
                    fail IMPLEMENTATION "DRC $sev [get_property NAME $v]: $desc"
                }
            }
        } err]} {
            note "could not list the $deck DRC violations ($err); read $file"
        }
    }

    catch {write_checkpoint -force [file join $out pincheck_rev1.dcp]}

    # The last word: write_bitstream refuses a design with a DRC error.
    if {$impl_done} {
        step write_bitstream \
            [list write_bitstream -force [file join $out pincheck_rev1.bit]]
    }
}

# ---------------------------------------------------------------------------
# The summary.
# ---------------------------------------------------------------------------
set vv "unknown"
catch {set vv [version -short]}

set fh [open [file join $out pincheck_summary.txt] w]
puts $fh "HD-EMG Rev1 pin check"
puts $fh "  Vivado $vv, part $part, [clock format [clock seconds] -format {%Y-%m-%d %H:%M}]"
puts $fh "  constraints: fpga/boards/hdemg_rev1_pins.xdc"
puts $fh "  pin map:     fpga/boards/hdemg_rev1_pinmap.csv ([llength $rows] nets, $n_ports ports)"
puts $fh ""
foreach q {"NETLIST TABLE" CONSTRAINTS "LVDS PAIRS" IMPLEMENTATION} {
    set verdict [expr {[lsearch -exact $failed_q $q] < 0 ? "PASS" : "FAIL"}]
    if {!$synth_ok && $q ne "IMPLEMENTATION"} { set verdict "NOT RUN" }
    puts $fh [format "  %-15s %s" $q $verdict]
}
puts $fh ""
if {[llength $fails] == 0 && $synth_ok} {
    puts $fh "RESULT: PASS -- Vivado accepts every pin assignment."
} else {
    puts $fh "RESULT: FAIL -- [llength $fails] problem(s):"
    foreach f $fails { puts $fh "  - $f" }
}
puts $fh ""
puts $fh "Notes ([llength $notes]):"
foreach n $notes { puts $fh "  - $n" }
puts $fh ""
puts $fh "DRC messages, all severities ([llength $drc_lines]):"
foreach d $drc_lines { puts $fh "  - $d" }
puts $fh ""
puts $fh [format "%-24s %-16s %-4s %-32s %-3s %-9s %s" \
              net port ball "pin function (Vivado)" bnk standard result]
foreach t $table { puts $fh $t }
close $fh

puts "PINCHECK summary: [file join $out pincheck_summary.txt]"
if {[llength $fails] == 0 && $synth_ok} {
    puts "PINCHECK RESULT: PASS"
} else {
    puts "PINCHECK RESULT: FAIL ([llength $fails] problem(s))"
    exit 1
}
