tb_rev1_rec_mux
fpga/sim/tb_rev1_rec_mux.sv
fpga/rtl/rev1/rec_mux.sv
fpga/rtl/rev1/crc32_byte.sv
post: python3 tools/rev1/record.py check fpga/sim/rev1/build/tb_rev1_rec_mux.bin --first-offset 0 --first-seq 0 --seq-resets 3 --t-tx-zero --expect fpga/sim/rev1/build/tb_rev1_rec_mux.exp
post: python3 tools/rev1/record.py check fpga/sim/rev1/build/tb_rev1_rec_mux_b.bin --first-offset 0xFFFFF000 --first-seq 0x12FFFFFE --t-tx-zero --expect fpga/sim/rev1/build/tb_rev1_rec_mux_b.exp
