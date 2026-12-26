# link_tx: records to the ESP over QSPI (DESIGN.md 5.4)
tb_rev1_link_tx
fpga/sim/tb_rev1_link_tx.sv
fpga/sim/models/esp_hd_model.sv
fpga/rtl/rev1/link_tx.sv
fpga/rtl/rev1/link_fifo.sv
fpga/rtl/rev1/link_asm.sv
fpga/rtl/rev1/link_shift.sv
post: python3 tools/rev1/check_link.py selftest
post: python3 tools/rev1/check_link.py check fpga/sim/rev1/build/tb_rev1_link_tx
