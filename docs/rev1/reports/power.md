# Power and supply currents (D6)

**Interim. The final figure waits for `rev1_core` (M7).** The desktop session
owns this file.

These are Vivado 2025.2 estimates, not measurements. Vivado itself rates them
"low confidence": no recorded signal activity was fed in, so it assumes how often
signals switch. The leakage and the pad figures depend much less on that guess.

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

## Still to do

- The same run on the real core, with the ESP bus, PSRAM, card and sensors active.
- Activity recorded in simulation and fed in, to get past "low confidence".
- A measurement on the first board.

To repeat it: `build_rev1.tcl` writes `power_typ.rpt` and `power_max.rpt` into
`fpga/vivado/build/rev1/`.
