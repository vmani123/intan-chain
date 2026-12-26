# The Rev1 board top from the pins: four headstage ports, ESP link, idle pins, lamps, button
tb_rev1_top
fpga/sim/tb_rev1_top.sv
fpga/sim/qspi_hd_monitor.sv
fpga/sim/unisim_stubs.sv
fpga/boards/hdemg_rev1_top.sv
fpga/rtl/rev1/port_sel.sv
fpga/rtl/rev1/rev1_core.sv
fpga/rtl/rev1/rev1_regs.sv
fpga/rtl/rev1/emg_stage.sv
fpga/rtl/rev1/fast_codec.sv
fpga/rtl/rev1/rec_mux.sv
fpga/rtl/rev1/crc32_byte.sv
fpga/rtl/rev1/ring_top.sv
fpga/rtl/rev1/ring_wr.sv
fpga/rtl/rev1/ring_rd.sv
fpga/rtl/rev1/ring_arb.sv
fpga/rtl/rev1/psram_qpi.sv
fpga/rtl/rev1/link_tx.sv
fpga/rtl/rev1/link_fifo.sv
fpga/rtl/rev1/link_asm.sv
fpga/rtl/rev1/link_shift.sv
fpga/rtl/rev1/stream_ctrl.sv
fpga/rtl/rev1/backchan_rx.sv
fpga/rtl/rev1/sd_spi_writer.sv
fpga/rtl/rev1/sens_reader.sv
fpga/rtl/rev1/sens_spi.sv
fpga/sim/models/psram_model.sv
fpga/sim/models/icm42688_model.sv
fpga/sim/models/mmc5983_model.sv
fpga/sim/models/sd_card_model.sv
fpga/rtl/gen/pattern_gen.sv
fpga/rtl/rx/spi_master.sv
fpga/rtl/rx/miso_phase_select.sv
fpga/rtl/rx/diag_mem.sv
fpga/rtl/rx/ctrl_regs.sv
fpga/rtl/rx/uart_rx.sv
fpga/rtl/rx/uart_tx.sv
fpga/upstream/rhd2164-emulator-rtl/rhd2164_emulator.sv
fpga/upstream/rhd2164-emulator-rtl/spi_frontend.sv
fpga/upstream/rhd2164-emulator-rtl/command_decoder.sv
fpga/upstream/rhd2164-emulator-rtl/register_file.sv
fpga/upstream/rhd2164-emulator-rtl/ddr_miso.sv
timeout: 1800
post: python3 tools/rev1/check_top_ports.py
post: python3 tools/rev1/check_top_ports.py --top fpga/boards/hdemg_rev1_pincheck_top.sv --names-only
