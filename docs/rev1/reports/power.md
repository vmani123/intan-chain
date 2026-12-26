# Power and supply currents (D6)

**Interim. The final figure waits for `rev1_core` (M7).** The desktop session
owns this file.

These are Vivado 2025.2 estimates, not measurements.

Design: `hdemg_rev1_top` at 58b46cf, `WITH_EMU` 0, 96 MHz, placed and routed. The
core inside is still the old `rx_top` (2,268 LUTs as logic, 2 block RAMs), so the
part that comes from logic will grow. It covers the FPGA only: not the headstages,
the ESP module, the PSRAM, the card, the sensors or the losses in the regulators.

## Result

| | Typical part, 25 C room | Worst part, 100 C chip |
|---|---|---|
| **Total** | **0.69 W** | **1.00 W** |
| of which leakage | 0.08 W | 0.38 W |
| VCCINT 1.0 V | 0.054 A | **0.324 A** (0.281 A of it leakage) |
| VCCAUX 1.8 V | 0.078 A | 0.118 A |
| VCCO 2.5 V (headstage LVDS) | **0.180 A** | 0.181 A |
| VCCO 3.3 V | 0.002 A | 0.004 A |
| VCCADC 1.8 V | 0.020 A | 0.030 A |
| VCCBRAM 1.0 V | 0.001 A | 0.012 A |

VCCO 3.3 V looks very small because the interim core keeps the ESP bus, the
PSRAM, the card and the sensors idle. Expect it to rise.

Where the typical 0.69 W goes: pads 0.47 W, the clock generator 0.10 W, leakage
0.08 W, and everything the design computes 0.04 W.

## With real switching activity

The table above lets Vivado guess how often signals switch ("low confidence" in its
own words). `fpga/vivado/power_rev1.tcl` records it in simulation instead: the board
top in its own testbench, one headstage streaming raw at 7.8 kS/s to the ESP bus at
8 MHz. Vivado then rates the result "medium".

| Total, typical part | |
|---|---|
| Vivado's guess | 0.687 W |
| Recorded, streaming | **0.660 W** |
| Recorded, idle | 0.657 W |

Streaming or not makes 3 mW of difference in the FPGA. The logic draws less than the
guess (VCCINT 0.031 A instead of 0.054 A, typical), and what remains is constant:
LVDS pads, clock generator, leakage. Only 1,230 of 8,616 nets could be matched by
name, but all the pins and clocks were among them.

## What stands out: the LVDS outputs

Two thirds of the typical figure is the twelve LVDS output pairs to the four
headstage ports. An LVDS driver draws the same current whether or not its signal
moves, and all twelve are on although only one port is used at a time.

Trial, same design with the three unselected ports switched to high impedance
(`OBUFTDS`), everything else unchanged:

| | All four ports driven | One port driven |
|---|---|---|
| Total, typical | 0.687 W | **0.376 W** |
| Total, worst case | 0.995 W | **0.684 W** |
| VCCO 2.5 V | 0.180 A | 0.055 A |

That is 0.31 W less on paper. **Nothing has been changed; this is a decision for
the owner**, for two reasons:

- A headstage that is plugged in but not selected would then see floating inputs
  on chip select and clock. It is only clean for ports with nothing plugged in.
- For exactly those ports the saving may be smaller than shown. Vivado assumes
  each pair ends in its 100 ohm resistor, which sits on the headstage. Without
  one the driver behaves differently, and only a measurement will tell.

## Tried and not worth it

Running the clock generator's oscillator at its lowest legal speed (600 instead of
960 MHz, still exactly 96 MHz out) saves 9 mW.

## Still to do

- The same run on the real core, with the ESP bus, PSRAM, card and sensors active.
- `power_rev1.tcl` on that build, at the 2 kS/s the board is meant for.
- A measurement on the first board.

To repeat it: `build_rev1.tcl` writes `power_typ.rpt` and `power_max.rpt` into
`fpga/vivado/build/rev1/`.
