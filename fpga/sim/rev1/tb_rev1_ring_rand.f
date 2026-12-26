tb_rev1_ring_rand
fpga/sim/tb_rev1_ring_rand.sv
fpga/sim/tb_rev1_ring_rig.sv
fpga/sim/models/psram_model.sv
fpga/rtl/rev1/psram_qpi.sv
fpga/rtl/rev1/ring_top.sv
fpga/rtl/rev1/ring_wr.sv
fpga/rtl/rev1/ring_rd.sv
fpga/rtl/rev1/ring_arb.sv
fpga/rtl/rev1/crc32_byte.sv
timeout: 3600
post: python3 tools/rev1/check_ring.py fpga/sim/rev1/build/tb_rev1_ring_rand_a11 fpga/sim/rev1/build/tb_rev1_ring_rand_one12 fpga/sim/rev1/build/tb_rev1_ring_rand_a15
