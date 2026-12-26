# ============================================================================
# build_rev1.tcl -- the whole Rev1 board: size, timing, DRC, power, bitstream.
#
#   vivado -mode batch -nojournal -source fpga/vivado/build_rev1.tcl \
#          [-tclargs [top:<module>] [strict:1] [PARAM:value ...]]
#
# With no argument it builds hdemg_rev1_top if that file exists and otherwise
# hdemg_rev1_pincheck_top, so the script itself could be tried before there was
# a design to build.
#
# Two constraint files: the generated pin file (hdemg_rev1_pins.xdc, never
# edited) and hdemg_rev1_timing.xdc (which paths are not real paths). If the
# second one does not match the design -- a name in it no longer exists --
# Vivado only warns, and the exception silently stops applying. That is made
# an error here.
#
# The build fails (non-zero exit) on: a failing setup or hold path, a DRC error
# or critical warning, a latch, a register with no clock, or a bus signal whose
# flip-flop did not end up in its pad (iob.txt lists every one). A bitstream
# that misses timing would produce bit errors that look like a wiring problem.
#
# Reports: fpga/vivado/build/rev1/   Bitstream: fpga/bitstreams/hdemg_rev1.bit
# ============================================================================

set root [file normalize [file join [file dirname [info script]] .. ..]]
set part xc7s50csga324-2
set top  ""
set gens {}
set strict 0
# A colon, not an equals sign: vivado.bat on Windows splits an argument at "=".
foreach a $argv {
    if {![regexp {^([A-Za-z_]\w*)[:=](.+)$} $a - n v]} { error "bad argument '$a', write NAME:value" }
    switch -- $n {
        top     { set top $v }
        strict  { set strict $v }
        default { lappend gens "$n=$v" }
    }
}
if {$top eq ""} {
    set top hdemg_rev1_pincheck_top
    if {[file exists [file join $root fpga boards hdemg_rev1_top.sv]]} { set top hdemg_rev1_top }
}
set real [expr {$top ne "hdemg_rev1_pincheck_top"}]
set name [expr {$top eq "hdemg_rev1_top" ? "hdemg_rev1" : $top}]
set out  [file join $root fpga vivado build [expr {$top eq "hdemg_rev1_top" ? "rev1" : $top}]]
# The variant with emulated headstages inside gets its own folder and bitstream,
# so it can never be taken for the board's normal build.
set emu [expr {[lsearch $gens "WITH_EMU=1*"] >= 0}]
if {$emu} { append name _emu; append out _emu }
file mkdir $out
file mkdir [file join $root fpga bitstreams]

set_msg_config -id {Synth 8-4445} -new_severity ERROR
set_msg_config -id {Synth 8-2898} -new_severity ERROR
set_msg_config -id {Vivado 12-180}  -new_severity ERROR
set_msg_config -id {Vivado 12-584}  -new_severity ERROR
set_msg_config -id {Vivado 12-4739} -new_severity ERROR

if {$real} {
    read_verilog -sv [lsort [glob [file join $root fpga rtl rx *.sv]]]
    read_verilog -sv [lsort [glob [file join $root fpga rtl rev1 *.sv]]]
    read_verilog -sv [file join $root fpga rtl gen pattern_gen.sv]
    set up [file join $root fpga upstream rhd2164-emulator-rtl]
    foreach f {rhd2164_emulator spi_frontend command_decoder register_file ddr_miso} {
        read_verilog -sv [file join $up $f.sv]
    }
    # Absolute paths, so $readmemh does not depend on the run directory.
    set mem [file join $root fpga upstream rhd2164-emulator-mem]
    set tf [open [file join $root fpga boards $top.sv] r]; set ttext [read $tf]; close $tf
    foreach {g f} {MEM_C0A chip0_A MEM_C0B chip0_B MEM_C1A chip1_A MEM_C1B chip1_B} {
        if {$emu && [regexp "\\m$g\\M" $ttext]} { lappend gens "$g=\"[file join $mem $f.mem]\"" }
    }
}
read_verilog -sv [file join $root fpga boards $top.sv]
read_xdc [file join $root fpga boards hdemg_rev1_pins.xdc]
set txdc [file join $root fpga boards hdemg_rev1_timing.xdc]
if {[file exists $txdc]} { read_xdc $txdc }

set gargs {}
foreach g $gens { lappend gargs -generic $g }
synth_design -top $top -part $part -include_dirs [list [file join $root fpga rtl rev1] [file join $root fpga rtl rx]] {*}$gargs
report_utilization -hierarchical -file [file join $out util_synth.rpt]
set latches [llength [all_latches -quiet]]

opt_design
place_design
phys_opt_design
route_design

report_timing_summary -max_paths 20 -report_unconstrained -file [file join $out timing.rpt]
report_utilization                   -file [file join $out util.rpt]
report_utilization -hierarchical     -file [file join $out util_hier.rpt]
report_io                            -file [file join $out io.rpt]
report_clock_utilization             -file [file join $out clocks.rpt]
report_clock_interaction             -file [file join $out clock_interaction.rpt]
report_cdc -details                  -file [file join $out cdc.rpt]
report_methodology                   -file [file join $out methodology.rpt]
report_exceptions                    -file [file join $out exceptions.rpt]
check_timing                         -file [file join $out check_timing.rpt]
report_datasheet                     -file [file join $out datasheet.rpt]
report_drc                           -file [file join $out drc.rpt]
write_checkpoint -force [file join $out routed.dcp]

# Power: typical first, then the worst case for the industrial part. No
# activity file: Vivado's default toggle rates, so these are estimates.
report_power -file [file join $out power_typ.rpt]
set_operating_conditions -grade industrial -process maximum -junction_temp 100
report_power -file [file join $out power_max.rpt]
reset_operating_conditions

set bad {}
foreach v [get_drc_violations -quiet] {
    set sev [get_property SEVERITY $v]
    if {$sev eq "Error" || $sev eq "Critical Warning"} {
        lappend bad "DRC $sev [get_property NAME $v]: [string map {"\n" " "} [get_property DESCRIPTION $v]]"
    }
}
if {$latches > 0} { lappend bad "$latches latch(es)" }

# Are the bus flip-flops in the pads? OLOGIC and ILOGIC are the pad sites.
# hdemg_rev1_timing.xdc explains why this matters more than a delay figure.
set fh [open [file join $out iob.txt] w]
proc ff_sites {cells} {
    set r {}
    foreach c $cells {
        if {[get_property -quiet PRIMITIVE_GROUP $c] ne "FLOP_LATCH"} continue
        lappend r "[get_property -quiet LOC $c]([get_property NAME $c])"
    }
    return $r
}
set idle_pads {}
if {$real} {
    foreach {dir pats} {
        out {afe_csn_p[*] afe_sclk_p[*] afe_mosi_p[*] qspi_sclk qspi_cs_n qspi_dq[*]
             buf_clk buf_cs_n[*] buf_io[*] sd_clk sd_cmd sd_dat[3]
             sens_sclk sens_mosi imu_cs_n mag_cs_n}
        in  {afe_miso1_p[*] afe_miso2_p[*] buf_io[*] sd_dat[0] imu_miso mag_miso}
    } {
        foreach p [get_ports $pats] {
            if {$dir eq "out"} {
                set sites [ff_sites [all_fanin -quiet -flat -startpoints_only -only_cells $p]]
                set want OLOGIC
            } else {
                set sites [ff_sites [all_fanout -quiet -flat -endpoints_only -only_cells $p]]
                set want ILOGIC
            }
            # No flip-flop at all: the design does not use this pad yet (a
            # constant output, an input nobody reads). Listed, not a failure;
            # with strict=1 it is one, for the finished design.
            if {[llength $sites] == 0} {
                puts $fh "none $dir $p"
                lappend idle_pads "$dir:$p"
                if {$strict} { lappend bad "pad $dir $p is not used by the design" }
                continue
            }
            set ok 1
            foreach x $sites { if {![string match "$want*" $x]} { set ok 0 } }
            puts $fh "[expr {$ok ? {ok  } : {FAIL}}] $dir $p  $sites"
            if {!$ok} { lappend bad "pad flip-flop: $dir $p is not registered in its pad: $sites" }
        }
    }
}
close $fh
set fh [open [file join $out check_timing.rpt] r]; set ct [read $fh]; close $fh
if {[regexp {There (?:is|are) (\d+) register/latch pins? with no clock} $ct - n] && $n > 0} {
    lappend bad "$n register pin(s) with no clock"
}
set wns [get_property SLACK [get_timing_paths -quiet -delay_type max]]
set whs [get_property SLACK [get_timing_paths -quiet -delay_type min]]
if {$wns eq ""} { set wns "none"; set whs "none" } elseif {$wns < 0 || $whs < 0} {
    lappend bad "timing: WNS $wns ns, WHS $whs ns"
}

puts "REV1 $top [join $gens ,] WNS=$wns WHS=$whs"
foreach f {util.rpt power_typ.rpt power_max.rpt} {
    set fh [open [file join $out $f] r]
    while {[gets $fh l] >= 0} {
        if {[regexp {^\|\s*(Slice LUTs|Slice Registers|Block RAM Tile|DSPs|Bonded IOB|Total On-Chip Power \(W\)|Dynamic \(W\)|Device Static \(W\)|Junction Temperature \(C\)|Vccint|Vccaux|Vccbram|Vcco33|Vcco25)\s*\*?\s*\|} $l]} {
            puts "REV1 $f $l"
        }
    }
    close $fh
}
if {[llength $idle_pads]} { puts "REV1 NOTE pads the design does not use yet: $idle_pads" }
if {[llength $bad]} {
    foreach b $bad { puts "REV1 PROBLEM $b" }
    puts "REV1 RESULT: FAIL, no bitstream written"
    exit 1
}
write_bitstream -force [file join $root fpga bitstreams $name.bit]
puts "REV1 RESULT: PASS, [file join $root fpga bitstreams $name.bit]"
