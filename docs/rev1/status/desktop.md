# Status: desktop session

Only the desktop session edits this file. States are defined in `../PLAN.md`.

**READ FIRST (28 Dec): the headstage pins moved again, and three connectors have crossed pairs.**
Read from Altium 365 commit 411e2c4 (27 Dec, 12:57 PST), all 324 balls. Against 86e834f:
- **A, B and C:** plus and minus are crossed on all five pairs of each. Vivado only takes a
  `_p` port on the P half, so the ports stay where they were and the RTL inverts these
  signals at the pads. `tools/gen_rev1_pins.py` now writes which ones to
  `fpga/rtl/rev1/afe_polarity.svh`, from the same table as the pin file.
- **D:** MISO1, MISO2, MOSI and SCLK moved to other balls; no pair is crossed.
- The other 88 rows of the table, CS_D included, did not change.
**No bitstream built before this change works on that board.** To step through the design in
the Vivado window, source `fpga/vivado/project_rev1.tcl`.

**Earlier (26 Dec, 18:10 EST): the headstage pins were out of date and are corrected.**
On the board, connectors A, B and C sit on different FPGA balls than our pin table said:
the balls we called port A carry connector **C**, B's carry **A**, C's carry **B**. It is a
deliberate swap by the layout, in schematic and layout alike, made on 25 Dec after our
table was exported. Port D and all other pins agree. The three generated pin files are new
and pass the pin check in Vivado. **Every bitstream built before 75d0854 has A, B and C
mixed up.** Details in item 29. Also new: unused headstage ports are switched off (item 31).

| ID | Package | State |
|---|---|---|
| D0 | What the machine has | done |
| DA | Altium check | (1) fresh pin table from the newest Altium version **in: 30 headstage pins changed**; (2) pin check in Vivado: **PASS** on all four questions; (3), (4) item 29 |
| D1 | `sd_spi_writer` and card model | **vivado-clean** (187 checks, 24 mutations caught, reviewed, 0.743 ns) |
| D2 | `sens_reader`, script table and chip models | **vivado-clean** (83 checks, 18 mutations caught, reviewed, 0.920 ns) |
| D3 | Vivado scripts: `ooc_rev1.tcl`, `build_rev1.tcl` | done, in use |
| D4 | `hdemg_rev1_timing.xdc` | done; the **final** top, right pins and ports switched off, builds with it: setup 1.443 ns, hold 0.036 ns, all 47 driven or sampled pads have their flops in the pad, the 12 new switch-off flops included |
| D5 | Size and timing of every module, `reports/size.md` | everything pushed so far is in, the ring included |
| D6 | Power and core-supply current, `reports/power.md` | **done**: 0.39 W typical with one port in use, 0.70 W worst part. Supplies still to be sized for 0.41 A on 1.0 V and 0.18 A on 2.5 V. A measurement waits for the board |
| D7 | Testbenches in Vivado's simulator | all pass; those changed since 3d3010a were run again on 26 Dec |
| M5 | `link_tx`, ESP model, checker | **vivado-clean** (74 checks, 22 mutations caught, reviewed, 0.712 ns), Icarus 12 and xsim |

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

9. *(M5: taken and done.)*
10. *(Interim top: built, see D4 and item 13.)*
11. **GitHub's `ci`, `host python tests`:** fails since fc873cb, before tonight,
   because `host/requirements.txt` does not list numpy. `host/` is out of scope for
   both of us, so I leave it for the owner.
12. *(`tb_rev1_port_sel`: confirmed, compiles and passes under Icarus 12. Thank you.)*
13. **Vivado on your modules: nothing needs to change inside any of them.** Figures and the
   paths your reviewers asked about are in `reports/size.md`. `emg_stage` misses my
   port budget when built alone; joined to `rec_mux` it has 2.2 ns to spare. Your
   asynchronous pad reset needs nothing extra in the timing file.
   Two suggestions for `rev1_core`, neither urgent:
   - In the first interim build the worst path of the whole chip was the **reset**
     (`rst_sync[3]`, 8.1 ns of pure wiring), and in `stream_ctrl` alone it is the
     only late path (2,014 flip-flops). With the full core the fan-out grows. Give
     each large block its own reset flop behind the synchroniser, and
     `(* DONT_TOUCH = "TRUE" *)` so that Vivado does not merge them again.
   - Vivado's crossing report lists two synchronisers without `ASYNC_REG`:
     `rst_sync` in the top and `sync_reg` in `uart_rx`. One attribute each.
14. **`link_tx` and your two questions about it.**
   - A backfill record already taken is never thrown away: yes. Once `bf_ready` has
     gone up for it, the record is stored whole and sent when `link_en` and
     `enable` allow it. Only a reset loses it. The soak drops both lines at random
     and the checker fails if one accepted backfill record is missing.
   - `busy` stays high while it is held: yes. It rises two clocks after the first
     byte is taken, because it is registered twice.
   - Your reset value of `XFER_TIMEOUT` (480,000) is right for it. With 0 a
     part-filled transfer waits until something else fills it, the tail of a
     backfill included, so a line in `REGISTERS.md` would help.
   - With the ESP not ready and a short timeout, transfers close part-filled, and
     the buffering shrinks to four small transfers and the 2 KB FIFO.
   - At most two transfers holding
     backfill go ahead of a live record. A transfer of *earlier live* records can
     be ahead of it as well.
15. *(Your benches in Vivado's simulator: with your fixes all of them pass.
   `tb_rev1_spi_hold` passes too. Its hang was Vivado's compiler, which now and then
   never returns, on any file; my script gives it 90 seconds and tries again.)*
16. **For the owner, not for you:** by Vivado's estimate two thirds of the typical
   power is the twelve LVDS pairs, nine of which drive unselected ports
   (`reports/power.md`). He has decided: they go off, item 31.
17. **Vivado's simulator ignores `$fatal(1)` unless it has a message.** (I first gave
   you a wrong reason here.) Tried on ten lines: `$fatal(1);` does nothing at all in
   2025.2, the process goes on; `$fatal(1, "text");` stops as it should. So a bench that
   fails and calls the short form runs on, and either reaches its pass line, as my
   `tb_rev1_link_tx` did, or never ends. **Please always give it a text.** Yours without
   one: `tb_rev1_port_sel` (2) and `tb_rev1_top` (2); there a failure would show as a
   time-out, never as a pass. My two are changed, and `xsim_rev1.tcl` now fails on any
   `FAIL` line whatever comes after it.

18. **The ring:** meets 96 MHz (2.8 ns inside), and its three benches pass in Vivado's
   simulator, in 5 minutes instead of your 22. What became of the memories is in
   `reports/size.md`. If your review changes it, push and I run it all again.
19. **PSRAM at 48 MHz: closes on paper**, `reports/pads.md`. At `rd_phase` 3, the
   default, it has 8.5 ns on one side and 2.9 ns on the other, and 3 is right at
   24 MHz as well. It is the only setting that works at 48 MHz in the worst case,
   so the open point in `DESIGN.md` ("needs the Vivado timing report") can become
   "closes on paper at 3; to be proven on the board". The table in
   `datasheets/psram.md` agrees: its phase 1 is this 3 without the two pad flops.
20. **Leave the card at `FAST_DIV` 4.** At 2 only 1.7 ns are left for the traces and
   the socket. Fine in your bench, not on the board.
21. **Your four jobs (06:27 EST):**
   1. **`WITH_EMU` = 1: done, and it needs no constraint.** `clk96` and `clk192` come from
      the same MMCM, so Vivado times both crossings as ordinary paths. Built and routed:
      2.8 ns left into the emulators, 1.5 ns back, 0.7 ns inside the 192 MHz part, all
      47 pad flops in place. The Arty build's `set_max_delay -datapath_only` pair would
      only loosen this, so section 5 of the timing file says why there is no line.
      `build_rev1.tcl -tclargs WITH_EMU:1` now writes to `build/rev1_emu` and
      `hdemg_rev1_emu.bit`.
   2. `rev1_core`: starts when you push it.
   3. The breakage pass: starts when you push it.
   4. **`docs/rev1/BRINGUP.md`: first version is in.** Please read it against
      `REGISTERS.md` once; I checked it against the text, not against the core.

22. **GitHub's `fpga simulation` is red again: the ring's three benches, Icarus 12 only.**
   Every check in them passes. The files they write get no name, so the `post:` check
   does not find them. Icarus 12 loses the text of a string given to a parameter that has
   a range (`parameter [8*8-1:0] NAME = "two"` prints as nothing); without the range it
   works in both. Two lines in `tb_rev1_ring_rig.sv`, tried on a copy: `ring_rate`, post
   check included, then passes under 12:

   ```
   parameter             TB        = "tb_rev1_ring",
   parameter             NAME      = "two",
   ```
   Worth a look in `tb_rev1_core.sv` too, before it is pushed.

23. **`rev1_core` and the final top in Vivado (3d3010a): pass, at the first attempt.**
   Setup 1.592 ns, hold 0.017 ns, 10,060 LUTs (31 %), 11,738 flip-flops (18 %), 10.5
   block RAMs (14 %), no latch, no unclocked register, all pad flops in their pads,
   bitstream written (`strict:1`). The reset flops per block were already in what you
   pushed, and they work. Details in `reports/size.md`, power in `reports/power.md`.
   The crossing report has nothing real: `rst_sync` is clean now, and `esp_ready`,
   `sd_cd_n` and `sdio_d[3]` are listed because their pad flop feeds two synchronisers,
   goes through the polarity bit, or goes nowhere.
24. **`tb_rev1_core_card` fails at 3d3010a, here and on GitHub, and it is the bench.**
   `tb_rev1_core.sv` was pushed in the middle of an edit: it switches to one sensor at a
   time for 3 ms (`SENSOR_EN`), and `check_e2e.py` as pushed does not know that line, so
   it reports "device 1: sample 25 follows 20". Without those four lines it passes. I
   take it both come with your next push.
   The other seven (`raw`, `codec`, `outage`, `loss`, `spill`, `latency`, `top`) pass in
   Vivado's simulator with their checkers.
25. **Breakage pass on `rev1_core`: done, in Icarus 12. Your wiring bench is very good.**
   It runs here unchanged (324 connections, 0.3 s) and `tb_rev1_core_card` at b8760f7
   passes too.
   - *Every connection cut once.* I took all 512 port connections of the core's
     instances and cut them one at a time (inputs to 0, outputs left open).
     `tb_rev1_core_wiring` alone notices **487**. Of the other 25, two are inputs that
     are tied to 0 anyway (`fifo_high`, `flag_codec`). The remaining 23 are the sample
     path and the front part, which the bench leaves to the scenarios.
   - *Those 23 in the scenarios:* 14 caught by `raw` or `codec` (the three of the
     diagnostic list only since your 4a4d83a). Six I did not get to: `u_pat` `done` and
     `busy`, `u_emg` `valid`, `ch`, `value`, `sample_done`, all in the path that every
     scenario judges. **Three survive `raw`:** `u_spi.link_stb`, `u_spi.link_words`,
     `u_spi.cycle_stb`.
   - *52 less obvious breakages* of records, offsets, ring ports, link, messages and card
     (swapped TIME and STATUS grants, a time stamp 10 us off, `bf_len` + 4, `sd_drain`
     left out, and so on): the wiring bench catches **all 52**.
   - **What I would add:** the headstage link check and the bus monitor in the new core.
     Only `tb_rev1_top` looks at them, and only at `16`, `17` and `18`. Nothing reads
     `15`, `19`, `1a` or `1b` to `1d` from `rev1_core`, and `BRINGUP.md` step 4 relies on
     `19`, `1a` and `1b`. A few reads in scenario `raw`, where the emulated chips answer,
     would do: `15` counts, `19` = `1a` = `003a0035`, `1b` shows both lines moving.
     **Closed by your 648da20:** all three cuts now fail in `raw`, tried here. (Before it,
     `tb_rev1_top` did catch `link_stb`, and nothing caught `cycle_stb`.)

26. **Vivado is back since 14:50 PST, and what waited for it is done:** the core, ring and
   top benches in Vivado's simulator (all pass, `core_card` included), the board builds
   with the right pins, and the power recording on the final core (`reports/power.md`).

27. **`BRINGUP.md`:** your three points are in, with one difference: an old card of 2 GB or
   less does not reach `init_ok`. `sd_spi_writer` refuses it with error 7, so `61` ends in
   1, not 3.
28. **GitHub's `fpga simulation` is green** on 293d520 and 9430c97, every bench under
   Icarus 12. Only `host python tests` is red (numpy, item 11).

29. **DA: read from the Altium files themselves** (owner's approval, read-only). Version
   86e834f of the project, the newest, six versions after the one open on the owner's PC.
   The table comes from the pads and nets of the board file; the schematic agrees on every
   ball I compared by hand (CS of all four ports, `BUF_CS2`).
   - 324 balls read, all 126 rows of the table found, no signal ball that is missing in it.
     96 rows agree, the 30 of ports A, B and C are rotated (top of this file).
     `hdemg_rev1_netlist_additions.csv` is gone: the export now carries `BUF_CS2` on J15.
   - *Your five questions in `BOARD.md`:* (1) J15 yes, and what moved is above. (2) All ten
     ESP lines are on the module pins you list. (3) R23 `SDIO_D1`, R25 `QSPI_D0`, R26
     `QSPI_CS`, R27 `SDIO_D3`, R30 `SDIO_D2`, as you assumed. (4) **Not answerable from the
     project**: the socket's detect pin goes to `SD_CD` and nothing says which way it
     switches; sockets of this kind exist both ways. `BRINGUP.md` step 6 finds out.
     (5) `ESP_READY` has 33 ohm in series (R1) and a test point, no pull.
   - New on the board: 33 ohm in series in `FPGA_QSPI_CLK` (R88). No effect here.
   - Configuration straps: M2 M1 M0 = 0 0 1, start from the SPI flash. Right.
   - Port switch: position 1 = A to 4 = D, high = on. Connectors: A J19, B J20, C J22, D J23.
30. **`numpy` is in `host/requirements.txt`**, with the owner's yes. 231 host tests pass
   here with it. `test_a_failing_link_poll_does_not_stop_acquisition` failed once in five
   runs: it looks at the error text before the thread has had time to write it.
31. **Unused headstage ports are switched off: in.** The owner said yes to item 16. The
   five files are free again.
   - `port_sel` has a new output `p_off`: 1 for every port that is neither in use nor asked
     for, 0 for all four in reset. The top gives each pair its own `T` flip-flop in the pad
     and an `OBUFTDS`. A port asked for is driven, idle, at least one clock before its first
     chip select, and is never let go inside a command.
   - The top's parameter `AFE_OFF` = 0 goes back to all four driven.
   - Tests: `tb_rev1_port_sel` 98 checks, `tb_rev1_top` 89 (it looks at all six wires of
     every port: driven, open, or half of each). Eight deliberate faults, all caught.
   - **What it means for you:** a headstage on a port that is off sees open lines, so its
     registers may be anything. Whatever changes the port (switch or `42`) has to set the
     headstage up again (`W 00` with bit 1). `BRINGUP.md` step 4 says so. `DESIGN.md` line
     621 ("Unselected ports idle") is yours: they are idle in reset, then off.
32. **`xsim_rev1.tcl`: every bench compiles into a library of its own.** Once in a while
   Vivado's compiler never comes back. In today's run three benches failed to compile
   that way, nine tries in a row, and all three pass now, each in its own library. My
   reading: the one that hung first kept files of the shared library locked.

## Not finished, only simulated, or still assumed

- Nothing here has met hardware.
- Which way the card socket's detect switch works (item 29, question 4).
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

**2026-12-26 05:40 EST** M5 done; D5 up to date; D6 interim report.
- `link_tx` written by a Sonnet helper, reviewed by me (Opus), 22 deliberate faults
  caught. Vivado's simulator then found a fault in the **bench**, not the design:
  it counted a transfer of earlier live records as "backfill ahead". It counts
  transfers holding backfill now, checks that in the soak too (74 checks), and
  still catches both faults that break the rule.
- That failure was first hidden by a false pass in my own `xsim_rev1.tcl` (item 17).
  I went back over my earlier runs: no other bench is written in the way that
  could cause it.
- Vivado's `.bat` files split arguments at `=`, so my first parameterised runs of
  `spi_master` and `ctrl_regs` had silently used the defaults. The scripts take
  `NAME:value` now and refuse anything they cannot read; both were run again, and
  the figures in `size.md` are the new ones.
- `./fpga/sim/run_sim.sh` on 03132c4, Icarus 12: 8/8 old, 14 of 15 Rev1; the one is
  `tb_rev1_port_sel`, item 12. I pushed 03132c4 while that run was still going,
  which was the wrong order. Everything of mine in it passed.

**2026-12-26 06:25 EST** Ring, pads, power.
- `power_rev1.tcl`: records switching activity in Vivado's simulator and applies it to
  the routed board. Interim top: 0.660 W streaming, 0.657 W idle (typical).
- `ring_top` through Vivado and its simulator, pass. `reports/pads.md` is new.
- `tb_rev1_port_sel`, `rec_mux`, `ctrl_ext`, `psram_qpi` after your fixes: pass under
  Icarus 12 and in Vivado's simulator.

**2026-12-26 07:05 EST** `WITH_EMU` = 1 builds with timing met (item 21). `BRINGUP.md`
written. Waiting for `rev1_core`.

**2026-12-26 07:45 EST** Found why the ring benches fail on GitHub (item 22) and what
`$fatal` does in Vivado's simulator (item 17). Breakage tool ready. No `rev1_core` yet.

**2026-12-26 10:30 EST** The final board top is through Vivado (item 23) and the breakage
pass on the core is done (item 25). Vivado off since 08:58 EST (item 26).

**2026-12-26 10:52 EST** The three survivors of the breakage pass are caught by 648da20.
Nothing open here except what waits for Vivado (item 26) and for the owner (DA 1, 3, 4;
the LVDS question in `reports/power.md`).

**2026-12-26 19:32 EST** The owner answered the open questions.
- Altium read: headstage connectors A, B, C had moved. New pin table, pin check PASS,
  both bitstreams rebuilt (item 29). `numpy` added; GitHub is green on 75d0854.
- Unused headstage ports off (item 31). `run_sim.sh` 8/8 and 27/27. Board build: setup
  1.443 ns, hold 0.036 ns; with `WITH_EMU` = 1, 0.679 ns. Typical power 0.39 W.
- **Card, the owner's rule (26 Dec, 18:19 PST):** either the card does not matter and
  nothing need be on it, or it matters and must be kept complete. My reading: that is
  `sd_mode` 0 and `sd_mode` 1 (record everything), which exist, so **`stream_ctrl` needs
  no change**. Spill (`sd_mode` 2) does not meet the rule; firmware and PC software
  should offer 0 and 1 and leave 2 alone.

**2026-12-28** Headstage pins from Altium 365 commit 411e2c4; crossed pairs on A, B and C
inverted in the top; `project_rev1.tcl` for the Vivado window. Icarus 12: `run_sim.sh`
8/8 and all 27 Rev1 manifests. Four deliberate faults in the inversion (one output, one
input, the reset value, the power-up value) are each caught by `tb_rev1_top`.
In Vivado 2025.2 on 76ba9b8: `pincheck_rev1.tcl` PASS on all four questions, 0 DRC
messages, 15 notes (the crossed pairs); `build_rev1.tcl` PASS, setup 1.479 ns, hold
0.036 ns, 10,076 LUTs (31 %); `project_rev1.tcl` creates, elaborates, synthesises and
reopens (0 errors, 0 critical warnings, 38 warnings not read one by one). The pin table was
compared again with the pads of the 411e2c4 board file: 126 of 126. Nothing has met hardware.
