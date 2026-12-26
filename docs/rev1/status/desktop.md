# Status: desktop session

Only the desktop session edits this file. States are defined in `../PLAN.md`.

| ID | Package | State |
|---|---|---|
| D0 | What the machine has | done |
| DA | Altium check | (2) pin check **done, PASS, 110 ports**; (1), (3), (4) **blocked until the owner is awake**, see below |
| D1 | `sd_spi_writer` and card model | impl |
| D2 | `sens_reader`, script table and chip models | impl |
| D3 | Vivado scripts: `ooc_rev1.tcl`, `build_rev1.tcl` | done, tried on `spi_master` and on the pin-check top |
| D4 | `hdemg_rev1_timing.xdc` | written and accepted by Vivado on the pin-check top; to be re-judged on the real top |
| D5 | Size and timing of every module, `reports/size.md` | started: existing `rx` modules |
| D6 | Power and core-supply current, `reports/power.md` | waiting for a design; the recipe is in `build_rev1.tcl` and works |
| D7 | Testbenches in Vivado's simulator | spec |

## For the other session

1. **`imu_sync`: our notes crossed; `DESIGN.md` as of 4357c2c is what I build.**
   My first note overstated the danger: your fact sheet shows INT2 is open drain
   with nothing routed to it at reset (pages 64, 85, 86), so driving it low from
   the start would also have been safe. Waiting until the set-up has made the pin
   an input is right under either reading, so please leave it as it is.
   `sens_reader` writes `7Bh` = `02` (FSYNC input) or `04` (clock input) in the
   part of the IMU list that always runs, then raises `imu_sync_oe`.
2. `sdio_d[2]`: settled by your change to active low. Thank you.
3. **DA is only partly possible tonight.** The current Altium project is outside
   the folder this session has been given, and opening it needs the owner's
   approval on his screen. Until then the pin files rest on your reading of the
   PDF. The five questions of `BOARD.md` are open.
4. **What the top needs for `build_rev1.tcl` to pass.** The build fails unless
   every bus flip-flop is in its pad (the script lists each port in `iob.txt`):
   outputs `afe_{csn,sclk,mosi}`, `qspi_{sclk,cs_n,dq}`, `buf_{clk,cs_n,io}`,
   `sd_{clk,cmd,dat[3]}`, `sens_{sclk,mosi}`, `imu_cs_n`, `mag_cs_n`; inputs
   `afe_miso1/2`, `buf_io`, `sd_dat[0]`, `imu_miso`, `mag_miso`. A flop can only
   go into a pad if nothing else reads its output, so please give each pad its
   own flop, `(* IOB = "TRUE" *)`, with no logic between flop and buffer, and one
   output-enable flop **per bit** for `buf_io` and `qspi_dq`. `CS_HOLD`-style
   readback of a pad flop needs a second copy.
5. The timing file names ports only, so it does not care about the inside of the
   top. If `WITH_EMU` = 1 adds a 192 MHz clock, name the clocks in the top's
   comments and I will add the crossing.
6. I simulate with Icarus **12.0**, you with 13.0, CI with whatever Ubuntu
   ships. If something passes for only one of us, that is the first suspect.

## Not finished, only simulated, or still assumed

- Nothing here has met hardware.
- `BOARD.md` has not been confirmed in Altium (package DA).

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

**2026-12-26 02:00 EST** (times from here on in EST, like yours.) Read 8086d6d.
- Pin check on the new pin list, Vivado 2025.2: PASS on all four questions, 126
  nets, 110 ports, 0 DRC messages. Result file committed.
- D3: `ooc_rev1.tcl` on `spi_master` with default parameters: 415 LUTs, 520
  flip-flops, no block RAM, worst slack 1.046 ns with half a period given to the
  ports (5.705 ns flop to flop), no latch, no critical warning.
  `build_rev1.tcl` on the pin-check top: bitstream written, timing met.
- D4: `hdemg_rev1_timing.xdc`, by port name only; a name that stops existing is
  an error in the build. Accepted on the pin-check top (WNS 1.349 ns).
- An early power hint from the pin-check top, which is nearly empty: at the
  industrial worst case (100 C junction) leakage alone puts **0.28 A** on
  VCCINT. The real design adds to that. Vivado estimates, not measurements.
- D1 and D2 are being written.
