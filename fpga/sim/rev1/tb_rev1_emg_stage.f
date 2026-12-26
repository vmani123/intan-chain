tb_rev1_emg_stage
fpga/sim/tb_rev1_emg_stage.sv
fpga/rtl/rev1/emg_stage.sv
fpga/rtl/rev1/fast_codec.sv
fpga/rtl/rev1/rec_mux.sv
fpga/rtl/rev1/crc32_byte.sv
fpga/rtl/gen/pattern_gen.sv
post: python3 tools/rev1/record.py check fpga/sim/rev1/build/tb_rev1_emg_stage.bin --first-offset 0 --first-seq 0 --t-tx-zero --strict --expect fpga/sim/rev1/build/tb_rev1_emg_stage.exp
