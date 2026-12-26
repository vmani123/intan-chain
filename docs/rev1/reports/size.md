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

| Module | Commit | LUT | FF | BRAM | Slack ns | Inside ns | Result |
|---|---|---|---|---|---|---|---|
| `sd_spi_writer` | with this report | 591 (1.8 %) | 573 | 0 | 0.743 | 5.015 | pass |
| `sens_reader` (with `sens_spi`) | with this report | 592 (1.8 %) | 605 | 0 | 0.920 | 5.480 | pass |

## Existing receiver, for comparison

At 388e840, default parameters.

| Module | LUT | FF | BRAM | Slack ns | Inside ns | Result |
|---|---|---|---|---|---|---|
| `spi_master` | 415 | 520 | 0 | 1.046 | 5.705 | pass |
| `frame_builder` | 101 | 148 | 0 | 2.339 | 6.041 | pass |
| `qspi_master` | 135 | 180 | 0 | 2.542 | 5.913 | pass |
| `rx_top` (all of it) | 2,564 (7.9 %) | 4,061 | 2 | 0.420 | 2.386 | pass |

`rx_top` has the least room inside (2.4 ns). Anything added to its longest path
should be checked again.

## Found by Vivado, not by simulation

- `sd_spi_writer`, first version: `d_ready` depended directly on `sess_stop`,
  `enable` and `d_valid`, slack -2.149 ns with the port budget. It is now driven
  from flip-flops.
