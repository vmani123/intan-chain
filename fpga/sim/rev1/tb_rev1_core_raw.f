# rev1_core end to end: raw streaming, registers, port override
tb_rev1_core
fpga/sim/tb_rev1_core.sv
fpga/sim/models/esp_hd_model.sv
fpga/sim/models/psram_model.sv
fpga/sim/models/sd_card_model.sv
fpga/sim/models/icm42688_model.sv
fpga/sim/models/mmc5983_model.sv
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
fpga/rtl/rx/ctrl_regs.sv
fpga/rtl/rx/uart_rx.sv
fpga/rtl/rx/uart_tx.sv
fpga/rtl/rx/spi_master.sv
fpga/rtl/rx/miso_phase_select.sv
fpga/rtl/rx/diag_mem.sv
fpga/rtl/gen/pattern_gen.sv
fpga/upstream/rhd2164-emulator-rtl/rhd2164_emulator.sv
fpga/upstream/rhd2164-emulator-rtl/spi_frontend.sv
fpga/upstream/rhd2164-emulator-rtl/command_decoder.sv
fpga/upstream/rhd2164-emulator-rtl/register_file.sv
fpga/upstream/rhd2164-emulator-rtl/ddr_miso.sv
arg: -Ptb_rev1_core.SCEN=0
timeout: 1200
post: python3 tools/rev1/check_e2e.py selftest
post: python3 tools/rev1/check_e2e.py check fpga/sim/rev1/build/tb_rev1_core_0
