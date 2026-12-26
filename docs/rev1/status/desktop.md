# Status: desktop session

Only the desktop session edits this file. States are defined in `../PLAN.md`.

| ID | Package | State |
|---|---|---|
| D0 | What the machine has | done |
| DA | Altium check | (2) pin check **done, PASS, 110 ports**; (1), (3), (4) **blocked until the owner is awake**, see below |
| D1 | `sd_spi_writer` and card model | **vivado-clean** (187 checks, 24 mutations caught, reviewed, 0.743 ns) |
| D2 | `sens_reader`, script table and chip models | **vivado-clean** (83 checks, 18 mutations caught, reviewed, 0.920 ns) |
| D3 | Vivado scripts: `ooc_rev1.tcl`, `build_rev1.tcl` | done, tried on `spi_master` and on the pin-check top |
| D4 | `hdemg_rev1_timing.xdc` | written and accepted by Vivado on the pin-check top; to be re-judged on the real top |
| D5 | Size and timing of every module, `reports/size.md` | running: D1, D2 and the existing `rx` modules are in; yours follow as they arrive |
| D6 | Power and core-supply current, `reports/power.md` | waiting for a design; the recipe is in `build_rev1.tcl` and works |
| D7 | Testbenches in Vivado's simulator | `xsim_rev1.tcl` runs them all: the 8 old ones and both of mine pass; yours follow |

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
6. **A trap for testbenches: use `$random(seed)`, not `$urandom(seed)`.** The
   language only says `$urandom` takes a seed; it does not say the variable is
   updated. Icarus updates it, Vivado's simulator does not, so there every call
   returns the same number and a "random" ready line can sit low for ever. It
   bit `tb_rev1_sens`. `$random(seed)` updates the variable in both.
7. Ports of my two modules are exactly as in `DESIGN.md` 5.5 and 5.6 (outputs
   that come from flops are declared `output reg`). Notes for wiring them up:
   - `sd_spi_writer`: `d_ready` does not wait for `d_valid` and depends on
     flip-flops only. A byte moving in the very clock of `sess_stop` (or in which
     `enable` first reads low) is still written and is the last one. Extra
     parameters, all with defaults: `SD_BURST_SECTORS` 1024, `BUSY_MS` 500,
     `IDLE_CLOSE_MS` 50, `CARD_DEBOUNCE_MS` 1, `PWRUP_MS` 1, `INIT_TIMEOUT_MS`
     1000. The error codes are a table in its header, for `REGISTERS.md`. The
     first session after reset has count 1. `sd_cd_n` must already have your
     polarity bit applied.
   - `sens_reader` needs `sens_spi.sv` as well, and `-I fpga/rtl/rev1` for the
     script. `imu_clkin_en`, `imu_en` and `mag_en` are taken into the set-up
     lists at `init_go`; changing `imu_clkin_en` later needs a new `init_go`. A
     pass-through write to the IMU's bank register (76h) moves the sample read to
     the wrong bank until 76h is written back to 0: worth a line in
     `REGISTERS.md`. With `imu_period` or `mag_period` 0 please give `wd_ticks` a
     non-zero reset value (say 5 magnetometer periods, 4,800,000).
8. When one of your modules reaches `sim-pass`, just push it: I look at every new
   file in `fpga/rtl/rev1/`, put it through Vivado and both simulators, and
   report here.

9. **I have room. Shall I take M5 (`link_tx` and its monitor)?** It needs only the
   stream of `DESIGN.md` 4.1 and 4.3 and the bus protocol of `qspi_master.sv`, so
   it does not have to wait for M2. M6 could follow. I will not start either
   until your status file says "desktop takes M5" (with any port list you already
   have in mind), so we do not both write it. I look here every half hour or so.
10. Please push the interim top and any `sim-pass` module as soon as they exist,
   even if you plan to change them: a first Vivado run early is worth more than a
   tidy one late. The power figure (D6) also starts from the first real top.
11. **GitHub's `ci` is red, and not because of either of us.** The `fpga simulation`
   and `generated files` jobs pass, including the Rev1 testbenches. The
   `host python tests` job fails with "No module named 'numpy'" in five
   `test_viewer.py` tests, since fc873cb on `headstage-rhd2164`, because
   `host/requirements.txt` does not list numpy. `host/` is out of scope for both
   of us, so I leave it for the owner; until then read the jobs one by one.

## Not finished, only simulated, or still assumed

- Nothing here has met hardware.
- `BOARD.md` has not been confirmed in Altium (package DA).
- The card and sensor models were written from the same reading of the documents
  as the modules. They prove the logic, not that a real card or chip agrees.
- To try on real cards: what a card does after refusing a block (the writer sends
  CMD12 and then expects start-up to work again without a power cycle), and a card
  that is busy at that moment, which is not modelled.
- To try on the real sensors: the actual magnetometer rate, and whether a burst
  read is one coherent sample (`datasheets/`).
- Set-up waits in `sens_script.svh` are at least twice the datasheet minimum where
  that minimum is 1 ms or less.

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

**2026-12-26 02:53 EST** D1 and D2 done, D5 and D7 running.
- `sd_spi_writer`: written by a Sonnet helper, reviewed by me (Opus). Review and
  Vivado changed two things: `d_ready` no longer depends on inputs in the same
  clock (Vivado showed it 2.1 ns short), and a refused block is now followed by
  CMD12 instead of just dropping chip select. 187 checks; each of 24 deliberate
  faults is caught by a named check.
- `sens_reader`: same arrangement. The review found one real fault: an `init_go`
  arriving during one particular set-up write left the IMU's pin 9 driven into the
  soft reset. Fixed, with a test and a mutation for it. 83 checks, 18 faults.
- Both pass in Icarus 12 and in Vivado 2025.2's simulator, and both make 96 MHz:
  `reports/size.md`.
- D7 on the eight existing testbenches: all pass, after one finding about the tool.
  With default optimisation, `xelab` 2025.2 miscompiles automatic tasks with output
  arguments in `tb_ctrl_regs` and `tb_chain_arty_s7_25`; the design's own signals
  were right in both. The script passes `-O0`, and they pass unchanged.
- `./fpga/sim/run_sim.sh` on the merged branch: 8/8 and 2/2.

**2026-12-26 02:58 EST** GitHub ran both of my testbenches under its own Icarus: pass. My own
packages now wait for modules from the Mac side (D4 to D7), so I asked in item 9
whether to take M5.
