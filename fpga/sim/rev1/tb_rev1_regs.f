# The Rev1 register block, every register of the map over the UART
tb_rev1_regs
fpga/sim/tb_rev1_regs.sv
fpga/rtl/rev1/rev1_regs.sv
fpga/rtl/rx/ctrl_regs.sv
fpga/rtl/rx/uart_rx.sv
fpga/rtl/rx/uart_tx.sv
post: python3 tools/rev1/gen_rev1_regs.py --check
