# Power and supply currents (D6)

The desktop session owns this file. These are Vivado 2025.2 estimates, not
measurements, and they cover **the FPGA only**: not the headstages, the ESP module, the
PSRAM, the card, the sensors or the losses in the regulators.

Design: the final board top with `rev1_core`, commit 3d3010a, `WITH_EMU` 0, 96 MHz,
placed and routed.

## For the layout: what the supplies must deliver

| Rail | Typical part, 25 C room | **Worst part, 100 C chip** |
|---|---|---|
| **1.0 V core** (VCCINT + VCCBRAM) | 0.125 A | **0.41 A** (0.30 A of it leakage) |
| 1.8 V (VCCAUX + VCCADC) | 0.098 A | 0.15 A |
| 2.5 V (headstage LVDS) | 0.180 A | 0.18 A |
| 3.3 V (FPGA pins only) | 0.003 A | 0.005 A |
| **Total power** | **0.76 W** | **1.07 W** |

- The 1.0 V figure has to be the worst case: leakage grows steeply with temperature and
  differs from chip to chip, and the regulator must also carry the start-up surge. Take
  a comfortable margin on top.
- The 3.3 V figure is only what Vivado charges for the FPGA's own output stages with its
  guess at the pins' activity. Everything else on that rail is far larger.
- Vivado calls this "low confidence" because it guesses how often signals switch. The
  leakage, the LVDS pads and the clock generator do not depend on that guess.

Where the typical 0.76 W goes: pads 0.47 W, the clock generator 0.10 W, leakage 0.08 W,
and everything the design computes about 0.11 W. The complete core adds 0.07 W to the
interim one.

## With real switching activity

`fpga/vivado/power_rev1.tcl` records in simulation how often signals switch, instead of
letting Vivado guess. So far this was done on the **interim** core (58b46cf): the board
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

Trial on the interim core, with the three unselected ports switched to high impedance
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

- `power_rev1.tcl` on the final core.
- A measurement on the first board.

To repeat it: `build_rev1.tcl` writes `power_typ.rpt` and `power_max.rpt` into
`fpga/vivado/build/rev1/`.
