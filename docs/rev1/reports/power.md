# Power and supply currents (D6)

The desktop session owns this file. These are Vivado 2025.2 estimates, not
measurements, and they cover **the FPGA only**: not the headstages, the ESP module, the
PSRAM, the card, the sensors or the losses in the regulators.

Design: the final board top with `rev1_core`, commit ffc3d07, `WITH_EMU` 0, 96 MHz,
unused headstage ports switched off, placed and routed.

**In short: about 0.4 W in normal use, 0.7 W with the worst chip at its hottest.** Before
the unused ports were switched off it was about 0.7 W and 1.0 W.

## For the layout: what the supplies must deliver

| Rail | Typical part, 25 C room, one port in use | **Worst part, 100 C chip: size for this** |
|---|---|---|
| **1.0 V core** (VCCINT + VCCBRAM) | 0.075 A | **0.41 A** (0.30 A of it leakage) |
| 1.8 V (VCCAUX + VCCADC) | 0.098 A | **0.15 A** |
| 2.5 V (headstage LVDS) | 0.055 A | **0.18 A** |
| 3.3 V (FPGA pins only) | 0.001 A | 0.005 A |

- **The right column has all four ports on**, on purpose: that is how they are while the
  chip is in reset, and with the top's parameter `AFE_OFF` = 0. The saving is battery life
  and heat, not a smaller regulator. In normal use the worst part takes 0.36 A, 0.15 A and
  0.057 A.
- The 1.0 V figure has to be the worst case: leakage grows steeply with temperature and
  differs from chip to chip, and the regulator must also carry the start-up surge. Take
  a comfortable margin on top.
- The 3.3 V figure is only what Vivado charges for the FPGA's own output stages. Everything
  else on that rail is far larger.

## Where the numbers come from

Vivado either guesses how often signals switch or takes it from a simulation
(`fpga/vivado/power_rev1.tcl`). The left column and the 0.4 W are from a simulation: the
board top in its own testbench, one headstage raw at 7.8 kS/s for about half of a 2 ms
window, PSRAM and ESP bus running, card and sensors idle. Vivado rates that "medium". The
right column is Vivado's guess, which is higher for the logic, on 3d3010a with all ports on.

| Total | Typical part | Worst part, 100 C |
|---|---|---|
| All four ports driven, guess (3d3010a) | 0.759 W | 1.068 W |
| One port driven, guess (ffc3d07) | 0.505 W | 0.814 W |
| **One port driven, recorded (ffc3d07)** | **0.393 W** | **0.703 W** |

- The guess for ffc3d07 is too high: Vivado does not know that three ports stay off, and
  apparently counts them as on part of the time (2.5 V at 0.078 A, not 0.055 A).
- 4,042 of 29,847 nets were matched by name; the rest is estimated from them.
- Of the typical 0.39 W, pads take 0.15 W, the clock generator 0.10 W, leakage 0.08 W and
  everything the design computes 0.06 W. Streaming or idle made 3 mW of difference on
  the interim core.
- Card and sensors at work are not in it. Recording the core's own scenarios, which use
  them, is too slow to finish. Their pins are few and slow.

## The LVDS outputs

An LVDS driver draws the same current whether or not its signal moves. With all twelve
pairs on they were most of the total, so the owner decided to switch off the ports that
are not in use. On paper that saves **0.31 W** (trial on the interim core: 0.687 W to
0.376 W, everything else unchanged).

- The real saving may be smaller for a port with nothing plugged in. Vivado assumes each
  pair ends in its 100 ohm resistor, which sits on the headstage. Only a measurement will
  tell.
- A headstage on a port that is off sees open lines; `BRINGUP.md` step 4 says what follows.

## Tried and not worth it

Running the clock generator's oscillator at its lowest legal speed (600 instead of
960 MHz, still exactly 96 MHz out) saves 9 mW.

## Still to do

- A measurement on the first board.

To repeat it: `build_rev1.tcl` writes `power_typ.rpt` and `power_max.rpt` into
`fpga/vivado/build/rev1/`.
