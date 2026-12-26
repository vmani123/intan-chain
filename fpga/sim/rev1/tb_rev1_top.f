# The Rev1 board top from the pins: four headstage ports, ESP link, idle pins, lamps, button
tb_rev1_top
fpga/sim/tb_rev1_top.sv
fpga/sim/qspi_hd_monitor.sv
fpga/sim/unisim_stubs.sv
fpga/boards/hdemg_rev1_top.sv
fpga/rtl/rev1/port_sel.sv
fpga/rtl/rx/rx_top.sv
fpga/rtl/gen/pattern_gen.sv
fpga/rtl/rx/spi_master.sv
fpga/rtl/rx/miso_phase_select.sv
fpga/rtl/rx/diag_mem.sv
fpga/rtl/rx/frame_builder.sv
fpga/rtl/rx/dgram_mem.sv
fpga/rtl/rx/slot_fifo.sv
fpga/rtl/rx/qspi_master.sv
fpga/rtl/rx/ctrl_regs.sv
fpga/rtl/rx/uart_rx.sv
fpga/rtl/rx/uart_tx.sv
fpga/upstream/rhd2164-emulator-rtl/rhd2164_emulator.sv
fpga/upstream/rhd2164-emulator-rtl/spi_frontend.sv
fpga/upstream/rhd2164-emulator-rtl/command_decoder.sv
fpga/upstream/rhd2164-emulator-rtl/register_file.sv
fpga/upstream/rhd2164-emulator-rtl/ddr_miso.sv
timeout: 900
post: python3 tools/rev1/check_top_ports.py
post: python3 tools/rev1/check_top_ports.py --top fpga/boards/hdemg_rev1_pincheck_top.sv --names-only
