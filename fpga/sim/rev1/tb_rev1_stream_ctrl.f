tb_rev1_stream_ctrl
fpga/sim/tb_rev1_stream_ctrl.sv
fpga/rtl/rev1/stream_ctrl.sv
fpga/rtl/rev1/rec_mux.sv
fpga/rtl/rev1/crc32_byte.sv
post: python3 tools/rev1/check_stream_ctrl.py selftest
post: python3 tools/rev1/check_stream_ctrl.py fpga/sim/rev1/build/tb_rev1_stream_ctrl.bin fpga/sim/rev1/build/tb_rev1_stream_ctrl.lst
