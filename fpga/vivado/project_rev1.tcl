# ============================================================================
# project_rev1.tcl -- the Rev1 board as a Vivado project, for clicking through
# elaboration, synthesis and implementation by hand.
#
# In Vivado's Tcl Console (forward slashes, also on Windows):
#
#   source C:/path/to/intan-chain/fpga/vivado/project_rev1.tcl
#
# It creates the project the first time and opens it after that. It starts no
# run. The sources are used where they are, not copied, so a `git pull` reaches
# the project; delete fpga/vivado/build/rev1_project to start afresh, which is
# needed when files were added or removed.
#
# Same files, part and include folders as build_rev1.tcl. That script is still
# the one that decides whether a bitstream may go on a board: it also checks
# the DRC, the pad flip-flops and the timing, which a project run does not.
# ============================================================================

set root [file normalize [file join [file dirname [info script]] .. ..]]
set dir  [file join $root fpga vivado build rev1_project]
set xpr  [file join $dir hdemg_rev1.xpr]

if {[llength [get_projects -quiet]] > 0} {
    error "a project is already open: close it first (File > Project > Close), then source this again"
}

if {[file exists $xpr]} {
    open_project $xpr
    puts "REV1 opened $xpr"
} else {
    file mkdir $dir
    create_project hdemg_rev1 $dir -part xc7s50csga324-2 -force

    set files [concat \
        [lsort [glob [file join $root fpga rtl rx *.sv]]] \
        [lsort [glob [file join $root fpga rtl rev1 *.sv]]] \
        [lsort [glob [file join $root fpga rtl rev1 *.svh]]] \
        [list [file join $root fpga rtl gen pattern_gen.sv]]]
    foreach f {rhd2164_emulator spi_frontend command_decoder register_file ddr_miso} {
        lappend files [file join $root fpga upstream rhd2164-emulator-rtl $f.sv]
    }
    lappend files [file join $root fpga boards hdemg_rev1_top.sv]
    add_files -norecurse -fileset sources_1 $files
    set_property file_type {Verilog Header} [get_files *.svh]
    set_property include_dirs [list [file join $root fpga rtl rev1] [file join $root fpga rtl rx]] \
        [get_filesets sources_1]
    set_property top hdemg_rev1_top [get_filesets sources_1]

    add_files -norecurse -fileset constrs_1 [list \
        [file join $root fpga boards hdemg_rev1_pins.xdc] \
        [file join $root fpga boards hdemg_rev1_timing.xdc]]

    update_compile_order -fileset sources_1
    puts "REV1 created $xpr"
}
puts "REV1 next: Open Elaborated Design, then Run Synthesis"
