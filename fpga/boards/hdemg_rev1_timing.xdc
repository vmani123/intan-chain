# ============================================================================
# hdemg_rev1_timing.xdc -- which paths on the Rev1 board are not clocked paths.
# ----------------------------------------------------------------------------
# hdemg_rev1_pins.xdc is generated and holds the pins and the 100 MHz clock.
# This file is written by hand and holds the timing exceptions, by port name
# only, so it does not depend on how the inside of the design is arranged.
#
# Every port of the board is in exactly one group below. A port added to the
# design and forgotten here shows up in the build's "unconstrained" section
# (fpga/vivado/build/rev1/timing.rpt), and a name here that no longer exists
# stops the build (fpga/vivado/build_rev1.tcl).
#
# WHY THERE ARE NO set_input_delay / set_output_delay LINES
#   The FPGA makes the clock of every bus on this board, at 1 to 48 MHz, as an
#   ordinary signal from a flip-flop in the pad, and it samples the answers
#   with a flip-flop in the pad at a moment chosen by a register (PHASE_SELECT
#   for the headstage, rd_phase for the PSRAM) or half a bus period away from
#   the edge (card, sensors). What a constraint could do for such a bus is
#   already done by using the pad flip-flops: every signal of the bus leaves
#   with the same fixed delay, and the router has no say in it. So these paths
#   get a plain upper bound, and the build script checks that the flip-flops
#   really are in the pads -- the thing that would silently change if someone
#   put logic after one.
# ============================================================================

# ----------------------------------------------------------------------------
# 1. Asynchronous inputs. Each one goes into a two-flop synchroniser, so there
#    is no arrival time to meet.
# ----------------------------------------------------------------------------
set_false_path -from [get_ports {rst_btn conn_sel[*] uart_rx}]
set_false_path -from [get_ports {esp_ready sdio_d[*]}]
set_false_path -from [get_ports {sd_cd_n imu_int1 mag_int}]

# ----------------------------------------------------------------------------
# 2. Outputs nobody samples against a clock: lamps, the UART (one bit is 833
#    clocks long), and the IMU's pin 9 (constant, or 32 kHz).
# ----------------------------------------------------------------------------
set_false_path -to [get_ports {led[*] uart_tx imu_sync}]

# The card is used in one-line mode: these inputs are not read, and data lines 0
# to 2 are never driven.
set_false_path -from [get_ports {sd_cmd sd_dat[3] sd_dat[2] sd_dat[1]}]
set_false_path -to   [get_ports {sd_dat[2] sd_dat[1] sd_dat[0]}]

# ----------------------------------------------------------------------------
# 3. Bus inputs, sampled in the pad at a moment the design chooses. 8 ns of
#    the 10.4 ns clock is far more than a pad flip-flop needs (about 2 ns) and
#    would be missed by a flip-flop placed across the chip.
# ----------------------------------------------------------------------------
set_max_delay -datapath_only -from [get_ports {afe_miso1_p[*] afe_miso2_p[*]}] 8.000
set_max_delay -datapath_only -from [get_ports {buf_io[*] sd_dat[0] imu_miso mag_miso}] 8.000

# ----------------------------------------------------------------------------
# 4. Bus outputs, clocks included, launched from the pads.
# ----------------------------------------------------------------------------
set_max_delay -datapath_only -from [all_clocks] -to [get_ports {afe_csn_p[*] afe_csn_n[*] afe_sclk_p[*] afe_sclk_n[*] afe_mosi_p[*] afe_mosi_n[*]}] 8.000
set_max_delay -datapath_only -from [all_clocks] -to [get_ports {qspi_sclk qspi_cs_n qspi_dq[*]}] 8.000
set_max_delay -datapath_only -from [all_clocks] -to [get_ports {buf_clk buf_cs_n[*] buf_io[*]}] 8.000
set_max_delay -datapath_only -from [all_clocks] -to [get_ports {sd_clk sd_cmd sd_dat[3]}] 8.000
set_max_delay -datapath_only -from [all_clocks] -to [get_ports {sens_sclk sens_mosi imu_cs_n mag_cs_n}] 8.000

# ----------------------------------------------------------------------------
# 5. The 192 MHz clock of a WITH_EMU = 1 build: no line here, on purpose.
#    clk96 and clk192 come from the same MMCM with a fixed phase, so Vivado
#    times both crossings between them as ordinary paths, with half a clk96
#    period each. That is stricter than any exception, and it is met: 2.8 ns
#    left into the emulators and 1.5 ns back (Vivado 2025.2). The clock itself
#    is derived from the MMCM's settings without help.
# ----------------------------------------------------------------------------
