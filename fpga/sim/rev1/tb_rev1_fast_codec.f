# C2: the codec in RTL, through emg_stage and a real rec_mux
tb_rev1_fast_codec
fpga/sim/tb_rev1_fast_codec.sv
fpga/rtl/rev1/emg_stage.sv
fpga/rtl/rev1/fast_codec.sv
fpga/rtl/rev1/rec_mux.sv
fpga/rtl/rev1/crc32_byte.sv
post: python3 tools/rev1/codec_ref.py selftest
post: python3 tools/rev1/codec_ref.py vectors --check
post: python3 tools/rev1/check_codec.py selftest
post: python3 tools/rev1/check_codec.py check fpga/sim/rev1/build/tb_rev1_fast_codec_vec.bin fpga/sim/rev1/build/tb_rev1_fast_codec_vec.exp --state fpga/sim/rev1/build/tb_rev1_fast_codec_vec.state --need coded=100 --need fallback=10 --need clear=4
post: python3 tools/rev1/check_codec.py check fpga/sim/rev1/build/tb_rev1_fast_codec_run.bin fpga/sim/rev1/build/tb_rev1_fast_codec_run.exp --state fpga/sim/rev1/build/tb_rev1_fast_codec_run.state --other 2 --need off=6 --need keyframe=20 --need coded=60 --need fallback=20 --need clear=8 --need dropped=6
post: python3 tools/rev1/check_codec.py check fpga/sim/rev1/build/tb_rev1_fast_codec_rst.bin fpga/sim/rev1/build/tb_rev1_fast_codec_rst.exp --need keyframe=1 --need coded=3
