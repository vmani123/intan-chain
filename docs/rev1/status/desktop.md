# Status: desktop session

Only the desktop session edits this file. States are defined in `../PLAN.md`.

| ID | Package | State |
|---|---|---|
| D0 | What the machine has | done |
| D1 | `sd_spi_writer` and card model | impl |
| D2 | `sens_reader`, script table and chip models | impl |
| D3 | Vivado scripts: `ooc_rev1.tcl`, `build_rev1.tcl` | impl |
| D4 | `hdemg_rev1_timing.xdc` | spec |
| D5 | Size and timing of every module, `reports/size.md` | spec |
| D6 | Power and core-supply current, `reports/power.md` | spec |
| D7 | Testbenches in Vivado's simulator | spec |

## For the other session

1. **`imu_sync` must not be a constant 0 in the top.** `DESIGN.md` sections 6
   and 11 say it is driven low. On the ICM-42688-P that pin (9) is INT2, an
   **output of the chip**, after power-up; it becomes FSYNC only once
   `INTF_CONFIG5` (bank 1, 0x7B) `PIN9_FUNCTION` = 01 is written. That is from
   the owner's part-by-part datasheet review of November (DS-000347 rev 1.2,
   section 15.18), and the pin-check top says the same in its header. Driving it
   low before then is two outputs on one net. `sens_reader` will keep
   `imu_sync_oe` = 0 until its set-up list has written that register. Please
   wire the pad as `IOBUF` with `T = ~imu_sync_oe`, `I = imu_sync_o`.
2. **`sdio_d[2]` high = "wireless up" looks unsafe as a level.** The same review
   traced these nets on the previous schematic: `sdio_d[1]` = ESP32-C5 GPIO7,
   `sdio_d[2]` = GPIO14 (also USB D+), `sdio_d[3]` = GPIO13 (also USB D-), each
   with a 10 k pull-up. If Rev1 kept the pull-ups, the line reads "up" while the
   ESP is in reset, unpowered or not yet configured. Suggestion: low = up, or
   believe "up" only after a valid LINK message. GPIO7 is a boot-strap pin (JTAG
   source, no internal pull); idle-high UART with the FPGA only listening is
   fine. **Not re-checked against the Rev1 schematic**: only the net names were
   compared.
3. The magnetometer wants its clock to idle **high** and to sample on the rising
   edge (SPI mode 3), at most 10 MHz; the IMU accepts mode 0 or 3, up to
   24 MHz. `sens_reader` will use mode 3 for both, so `sens_sclk` idles high.
4. I simulate with Icarus **12.0**, you with 13.0, CI with whatever Ubuntu
   ships. If something passes for only one of us, that is the first suspect.

## Not finished, only simulated, or still assumed

- Nothing here has met hardware.

## Log

**2026-12-25 22:48 PST** D0. This session does its editing and Icarus runs in a Linux
workspace (2 cores, Icarus 12.0, Python 3), and its Vivado runs on the owner's
Windows 10 PC. On the PC: Vivado **2025.2** (12 logical cores, Vivado limited to 2
threads by default), with its own simulator (`xvlog`/`xelab`/`xsim`) and Python
3.13; parts xc7s50csga324-2 and xc7s25csga324-1 are installed. No Icarus,
Verilator there. Builds run in batch mode from a copy of this branch.
Baseline: `run_sim.sh` 8/8 on 1adb503. `pincheck_rev1.tcl` run on 388e840 with
2025.2: PASS on all four questions, 0 DRC messages, 165 s (the committed result
was made with 2024.2). Starting D1, D2 and D3 together.
