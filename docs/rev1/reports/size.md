# Size and speed of each Rev1 module

Measured with `fpga/vivado/ooc_rev1.tcl` in Vivado 2025.2 on
xc7s50csga324-2: one module on its own, placed and routed, clock 96 MHz
(10.417 ns). **The desktop session owns this file.**

- *Slack* is the worst path of all, with half a clock given to whatever is
  connected to the module's ports. *Inside* is flip-flop to flip-flop only.
  Both must be positive.
- A pass also means: no latch, no critical warning.
- The chip has 32,600 LUTs, 65,200 flip-flops and 75 block RAMs (36 Kb each).
- These are figures for one module alone. The whole board comes out a little
  different, because Vivado merges and moves logic across modules.

## Rev1 modules

One block RAM here is 36 Kb; 0.5 is one RAMB18. Added up
(`emg_stage` and `rec_mux` as the joined row, `fast_codec` and `crc32_byte` being
inside others) this is 8,974 LUTs (28 %), 9,117 flip-flops (14 %) and 10.5 block
RAMs (14 %).

| Module | Commit | LUT | FF | BRAM | Slack ns | Inside ns | Result |
|---|---|---|---|---|---|---|---|
| `sd_spi_writer` | fd65515 | 591 (1.8 %) | 573 | 0 | 0.743 | 5.015 | pass |
| `sens_reader` (with `sens_spi`) | fd65515 | 592 (1.8 %) | 605 | 0 | 0.920 | 5.480 | pass |
| `link_tx` (with `link_fifo`, `link_asm`, `link_shift`) | 03132c4 | 443 (1.4 %) | 594 | 3.5 | 0.712 | 3.400 | pass |
| `rec_mux` | 5ce2161 | 363 (1.1 %) | 400 | 0 | 0.619 | 3.655 | pass |
| `emg_stage` with `fast_codec` | 58b46cf | 932 (2.9 %) | 757 | 3.0 | **-0.461** | 2.376 | `s_data` late when alone; **passes joined to `rec_mux`**, next row |
| `emg_stage` + `rec_mux` joined | 58b46cf | 1,278 (3.9 %) | 1,156 | 3.0 | 1.058 | 2.218 | pass |
| `fast_codec` alone | 58b46cf | 853 (2.6 %) | 560 | 2.5 | 0.863 | 2.878 | pass |
| `psram_qpi` | 5ce2161 | 202 (0.6 %) | 234 | 0 | 2.454 | 5.306 | pass |
| `ring_top` (with `ring_wr`, `ring_rd` twice, `ring_arb`), before its review | 9550603 | 2,491 (7.6 %) | 2,080 | 3.0 | 0.116 | 2.839 | pass |
| `backchan_rx` | abc0f1f | 140 (0.4 %) | 525 | 1.0 | 2.217 | 2.789 | pass |
| `rev1_regs` | abc0f1f | 655 (2.0 %) | 399 | 0 | 1.816 | 7.135 | pass |
| `stream_ctrl` | d8284ee | 1,503 (4.6 %) | 2,014, 1 DSP | 0 | **-0.597** | 2.416 | only the reset input is late, see below |
| `crc32_byte` | 5ce2161 | 39 (0.1 %) | 0 | 0 | | | logic only, no clock |
| `spi_master`, `CS_HOLD` 2 | 58b46cf | 418 (1.3 %) | 520 | 0 | 0.913 | 5.355 | pass |
| `ctrl_regs`, `EXT_EN` 1, `SPI_DIV_MIN` 1, `SPI_DIV_RESET` 3 | 58b46cf | 661 (2.0 %) | 417 | 0 | 2.372 | 3.972 | pass |

What the reviewers asked to have looked at:

- `emg_stage.mem` does become one RAMB18.
- `fast_codec` takes 2 RAMB36 and 1 RAMB18.
- `emg_stage` alone misses the port budget: `s_data` comes out of a block RAM and
  a multiplexer 0.46 ns too late, and `s_ready` runs through logic straight to
  `seq_clr`. The budget (half a clock for whatever is outside) is my own rule and
  a harsh one. With `rec_mux` really connected the same paths have 1.1 ns or more
  to spare, so **nothing needs changing**. It is the place to look first if the
  core later comes out slow.
- `rec_mux`: the worst path is `s_req` to the enable of the sequence counters,
  not the CRC register.
- `ring_top`: six RAMB18 (3.0 in the table): the write FIFO, three copies of the
  boundary index and one buffer per reader. The drop list (128 x 38) goes into
  lookup tables (104 of them). Tightest at a port: FIFO to `b_wdata`, 0.1 ns left
  with my half-clock rule, which `psram_qpi` does not need. Tightest inside: `wp`
  to the write of the drop list, nine levels of logic, 2.8 ns left.
- `rev1_regs`: `ext_addr` to `ext_rdata` and `oldest_off` to `ext_rdata` are both
  comfortable; no input path is worse than the 1.8 ns in the table.
- `stream_ctrl`: `st_due` is not among the worst paths; everything inside has
  2.4 ns or more (the worst is the length arithmetic, `job` to `d_len`). The one
  late path is the **reset input**, which has to reach 2,014 flip-flops in half a
  clock. With a reset flop of its own in `rev1_core` it gets the whole clock.
  Several `state` bits are plain wires from an input to an output; the script
  now lists such paths separately (`thru=`), because half a clock on each side
  leaves them nothing.

## The whole board

`fpga/vivado/build_rev1.tcl` on `hdemg_rev1_top` (`WITH_EMU` 0 unless noted).

| Commit | LUT | FF | BRAM | Setup ns | Hold ns | Pad flops | Result |
|---|---|---|---|---|---|---|---|
| **ffc3d07, right headstage pins, unused ports off** | **10,077 (31 %)** | **11,738 (18 %)** | **10.5 (14 %)** | **1.443** | 0.036 | 47 of 47 in their pads | **pass, bitstream written** |
| ffc3d07, `WITH_EMU` 1 | 10,484 (32 %) | 12,435 (19 %) | 26.5 (35 %) | 0.679 (at 192 MHz) | 0.036 | 47 of 47 | pass, bitstream written |
| 3d3010a, the final top with `rev1_core`, old pins | 10,060 (31 %) | 11,738 (18 %) | 10.5 (14 %) | 1.592 | 0.017 | 47 of 47 | pass |
| 58b46cf, interim core | 2,595 (8 %) | 4,194 (6 %) | 2 | 1.645 | 0.036 | 47 of 47 | pass |
| fbf6670, interim core, `WITH_EMU` 1 | 2,991 (9 %) | 4,841 (7 %) | 18 | 0.697 (at 192 MHz) | 0.036 | 47 of 47 | pass |

One DSP block is used, in `stream_ctrl`. No latch, no register without a clock, no
critical warning.

**`rev1_core` alone:** 9,960 LUTs, 11,639 flip-flops, 10.5 block RAMs, slack 0.943 ns
at the ports, 1.354 ns inside, pass. The reset flop per large block works: the reset is
no longer the problem it was in `stream_ctrl` alone.

The paths with the least room on the board, all near 1.6 to 1.7 ns:

1. the reset flop of `rev1_regs` to its registers (almost all wiring);
2. the block RAM of `emg_stage` through `rec_mux` to its CRC register, seven levels;
3. `rp` to the drop list inside `ring_wr`, ten levels. Alone in `rev1_core` this one is
   the worst, so it is what would break first if the clock ever went up.

Where it goes, in the placed board:

| Part | LUT | FF |
|---|---|---|
| ring (`ring_top`) | 2,600 | 1,937 |
| `stream_ctrl` | 1,264 | 1,915 |
| `ctrl_regs` | 1,154 | 434 |
| `emg_stage` with the codec | 972 | 757 |
| `pattern_gen` | 771 | 2,102 |
| `sd_spi_writer` | 573 | 573 |
| `sens_reader` | 561 | 573 |
| `link_tx` | 455 | 588 |
| `spi_master` | 433 | 520 |
| `diag_mem` | 379 | 236 |
| `rec_mux` | 241 | 375 |
| `rev1_regs` | 230 | 399 |
| `psram_qpi` | 185 | 234 |
| `backchan_rx` | 136 | 493 |

`pattern_gen` is the test pattern. It holds more flip-flops than any other part and could
go if space were ever short. It is not.

## Existing receiver, for comparison

At 388e840, default parameters.

| Module | LUT | FF | BRAM | Slack ns | Inside ns | Result |
|---|---|---|---|---|---|---|
| `spi_master` | 415 | 520 | 0 | 1.046 | 5.705 | pass |
| `frame_builder` | 101 | 148 | 0 | 2.339 | 6.041 | pass |
| `qspi_master` | 135 | 180 | 0 | 2.542 | 5.913 | pass |
| `rx_top` (all of it) | 2,564 (7.9 %) | 4,061 | 2 | 0.420 | 2.386 | pass |
| `rx_top` at 58b46cf | 2,535 (7.8 %) | 4,061 | 2 | 0.304 | 2.219 | pass |

`rx_top` has the least room inside (2.4 ns). Anything added to its longest path
should be checked again.

## Found by Vivado, not by simulation

- `sd_spi_writer`, first version: `d_ready` depended directly on `sess_stop`,
  `enable` and `d_valid`, slack -2.149 ns with the port budget. It is now driven
  from flip-flops.
