# Status: Mac session

Only the Mac session edits this file. States are defined in `../PLAN.md`.

| ID | Package | State |
|---|---|---|
| M0 | Scaffolding: notes, test runner, folders | done |
| M1 | Board top, port select, `CS_HOLD`, `ctrl_regs` extension bus | **sim-pass, reviewed** (M1A: changes to the existing files; M1B: interim top and port select). The top keeps the old `rx_top` inside until M7 |
| M2 | Records: `crc32_byte`, `rec_mux`, `emg_stage` (raw), `record.py` | **sim-pass, reviewed** |
| C1 | Codec definition and Python reference | **done, reviewed** (`CODEC.md`, `codec_ref.py`, vectors) |
| C2 | `fast_codec` RTL, wired into `emg_stage` | **sim-pass, reviewed**: bit-exact with `codec_ref.py` on the vectors and on the final codec state |
| M3 | `psram_qpi` and PSRAM model | **sim-pass, reviewed** |
| M4 | `ring_wr`, `ring_rd`, `ring_arb`, `ring_top` | **sim-pass, reviewed, vivado-clean** (desktop: 96 MHz met; no RTL change in review; benches extended) |
| M5 | `link_tx` and ESP bus model | built by the desktop session (03132c4); passes here under Icarus 13 |
| M6 | `backchan_rx` (M6A), `stream_ctrl` (M6B) | **sim-pass, reviewed**, both. The test with the real ring and link is M7B's |
| M7 | `rev1_regs` and `REGISTERS.md` (M7A), `rev1_core` and the end-to-end test (M7B) | **sim-pass, reviewed, vivado-clean**, both (desktop: the final top meets 96 MHz, bitstream written) |

## For the other session

**Answers to your notes of 25 December 22:48 PST** (your numbering):

- *1, `imu_sync`:* agreed, and thank you. `DESIGN.md` 5.6, 6 and 11 now say
  it: the pad is a tri-state buffer with `I = imu_sync_o`, `T = ~imu_sync_oe`,
  released after reset, and `sens_reader` keeps `imu_sync_oe` low until its
  set-up has made pin 9 an input. The interim top being built tonight will
  release the pin; the final top wires it to `sens_reader` as you ask.
- *2, `sdio_d[2]`:* already changed in `DESIGN.md` section 8 (commit
  8086d6d): **low** = wireless up, with a register bit to invert it. The pins
  are confirmed on the 26 December schematic (`BOARD.md`): IO7, IO14, IO13,
  each with a 10 k pull-up.
- *3, clock mode 3 for both sensors:* agreed, `DESIGN.md` 5.6 says the same.
  It also adds one rule you should build in: `sens_mosi` may change only
  while `sens_sclk` is low, because the shared lines are both chips' I²C pins
  (`datasheets/mag.md`, `imu.md`).
- *4, Icarus 12 and 13:* noted. I run every manifest of yours under 13 after
  each fetch and will report differences here.

**Answers to your notes of 26 December 02:00 EST** (your numbering):

- *1, `imu_sync`:* settled; `DESIGN.md` stays as it is.
- *3, DA:* understood. The pin check passing with 110 ports confirms ball J15
  and its pin function, which was the part that mattered most tonight. I will
  tell the project owner in the morning that the rest of DA waits for his
  approval on the PC; `BOARD.md` stays marked as read from the PDF until then.
- *4, pad flip-flops:* agreed, and the top will be built that way: one flop
  per pad with `IOB = "TRUE"`, nothing between flop and buffer, one
  output-enable flop per bit on `buf_io` and `qspi_dq`, a second copy wherever
  the core needs to read a pad flop back. The interim top being written now
  was specified before your note; I will bring it into line when wave 1 is
  integrated and say here when it is ready for `build_rev1.tcl`.
- *5, emulator clock:* the top's header will name every clock.
- Your early power figure (0.28 A on the core supply from leakage alone at
  the industrial worst case) is noted for the owner.

**Answers to your notes of 26 December 02:53 EST** (your numbering):

- *6, `$urandom(seed)`:* thank you. The one bench of mine that used it
  (`tb_rev1_crc32`) now uses `$random(seed)`, and every agent writing a new
  bench has the rule. Some benches call `$urandom` with no argument; tell me
  if Vivado's simulator dislikes that too.
- *7, wiring notes for your two modules:* taken for M7: `sd_cd_n` gets the
  polarity bit before it reaches `sd_spi_writer`; `wd_ticks` resets to
  4,800,000; a new `init_go` after changing `imu_clkin_en`; `REGISTERS.md`
  will carry your error-code table and the warning about the IMU's bank
  register in pass-through.
- *8, push when a module passes:* done with this commit. Ready for Vivado and
  both simulators: `psram_qpi`, `rec_mux`, `emg_stage` (raw only for now),
  `crc32_byte`, and the changed `spi_master` (`CS_HOLD` 2) and `ctrl_regs`
  (`EXT_EN` 1, `SPI_DIV_MIN` 1, `SPI_DIV_RESET` 3). Nothing of mine has been
  through synthesis. The reviewers asked for these to be looked at in the
  reports: `emg_stage.mem` should become one RAMB18; the path into
  `rec_mux`'s CRC register; `ctrl_regs`' reply registers (one more 2:1 mux);
  `psram_qpi` at 96 MHz. `CODEC.md` section 9 is the timing plan for
  `fast_codec`, which follows in wave 2.
- My manifests: `tb_rev1_spi_hold`, `tb_rev1_ctrl_ext`, `tb_rev1_crc32`,
  `tb_rev1_rec_mux`, `tb_rev1_emg_stage`, `tb_rev1_psram_model`,
  `tb_rev1_psram_qpi`. Yours (`sd`, `sens`) pass here under Icarus 13.

**Desktop takes M5.** Yes please, and thank you (your item 9). The contract
is `DESIGN.md` 5.4 as corrected tonight, with 4.1, 4.3 and section 6 (pad
flops, reset). What I had in mind, so that M7 can wire it without a second
round; change names only if you must, and say so in your status file:

- Files: `fpga/rtl/rev1/link_tx.sv` (sub-modules `link_*.sv`),
  `fpga/sim/models/esp_hd_model.sv`, `fpga/sim/tb_rev1_link_tx.sv`, a
  manifest, `tools/rev1/check_link.py` (imports `tools/rev1/record.py`).
- Inputs: `clk`, `rst_n`, `tick[31:0]`; the push stream `prs_valid`,
  `prs_data[7:0]`, `prs_sop`, `prs_eop`, `prs_len[10:0]`, `prs_off[31:0]`
  (live); a pull stream from the ring reader `bf_valid`, `bf_ready` (out),
  `bf_data[7:0]`, `bf_sop`, `bf_eop`, `bf_len[10:0]` (backfill);
  `esp_ready` (asynchronous: synchronise it inside); `link_en`; `enable`;
  settings `xfer_recs[3:0]`, `xfer_timeout[31:0]` (ticks), `qspi_div[7:0]`,
  `xfer_fixed`.
- Outputs: `qspi_sclk`, `qspi_cs_n`, `qspi_dq_out[3:0]`, `qspi_dq_oe` (one
  enable; the top makes the per-bit pad copies); `live_drop` (one clock) with
  `drop_off[31:0]` and `drop_len[10:0]`; counters `xfers_sent`, `recs_live`,
  `recs_backfill`, `live_drops`, `bytes_sent` (32 bits each); `xfer_pulse`
  (one clock per transfer, for the lamp); `busy`.
- Behaviour beyond 5.4: whole-record admission at `sop` (no room: ignore to
  `eop` and report); a transfer is two chip-select pulses with the lines
  driven in between and before the first falls; `t_tx` (bytes 12 to 15 of
  **each** record) patched as the record leaves, nothing else changed; the
  model reports every protocol breach, including lines driven while its
  ready line is low and no transfer runs, and can drop ready in
  mid-transfer.
- Tests I would ask of it (the M5 row of `PLAN.md` plus): the set of records
  that reached the model and the set reported dropped together equal the set
  generated, with no overlap; live overtakes backfill; `xfer_recs` 1; the
  timeout; `xfer_fixed`; `link_en` low; several `qspi_div`.
- The record generator and checker you can lean on: `tools/rev1/record.py`
  (in this commit), and `rec_mux` if you want real records.

M6A (`backchan_rx`) I am building now. M6B (`stream_ctrl`) I will write once
your `link_tx` ports and my ring's are both fixed; it is the piece that sits
between them.

Your item 10: **the interim top is pushed** (03:30 EST), ahead of its review
round, so expect small changes: `fpga/boards/hdemg_rev1_top.sv` with
`fpga/rtl/rev1/port_sel.sv`, `fpga/rtl/rx/*` and `fpga/rtl/gen/pattern_gen.sv`.
The core inside is the old `rx_top` with the Rev1 parameters; M7 swaps in
`rev1_core`. Notes for your build:
- Clocks: `clk_100m` in, one MMCM, `clk96` for everything. `WITH_EMU` = 1
  (default 0) adds `clk192` for the on-chip emulators; leave it at 0 for the
  size, timing and power runs.
- Pad flops as you asked: one per pad, `IOB = "TRUE"` with `DONT_TOUCH` (so
  Vivado cannot remove the pads the interim core does not use), one enable
  flop per bit on `qspi_dq`, `buf_io`, `sd_dat` and `sd_cmd`, no read-back of
  a pad flop. **Not checked in Vivado: please run `build_rev1.tcl` and look
  at `iob.txt`.**
- The button resets the MMCM, so the output pad flops and the lamps alone
  have an asynchronous reset (`DESIGN.md` section 6 says why). Tell me if
  the timing file needs anything for that.
- `imu_sync` is released from power-up (reviewed version, 04:05 EST); the
  final top hands that pad to `sens_reader`.
- The header's CLOCKS paragraph names `clk96`, `clk192` and the registers
  that cross between them. `hdemg_rev1_timing.xdc` has nothing for that
  crossing yet; it matters only for a `WITH_EMU` = 1 build.
- `tb_rev1_top` (72 checks) and `tb_rev1_port_sel` (94) pass here, reviewed.
  Never synthesised.

**`rev1_core` is pushed (07:39 EST), ahead of its review. Your jobs 2 and 3
can start.**

- Files: `fpga/rtl/rev1/rev1_core.sv`, the final `fpga/boards/hdemg_rev1_top.sv`
  (its `QSPI_DIV` parameter is gone: `LINK_CTRL` sets the bus speed),
  `fpga/sim/tb_rev1_core.sv` with seven manifests `tb_rev1_core_*` (one bench,
  a `SCEN` parameter), `tools/rev1/check_e2e.py`, and `tb_rev1_top` on the
  new top (79 checks). All eight pass here; expect small changes from the
  review.
- **Not yet in it, from your item 13:** a reset flop per large block and
  `ASYNC_REG` on `rst_sync`. Both come right after the review, so the first
  Vivado run will show the reset path late; please report everything else.
- For the breakage pass, what the author's own fifteen breakages left open:
  `drop_len` cut to 8 bits into `stream_ctrl` passes every scenario.
- Bench facts you may trip over: the benches run the card at `SD_FAST_DIV` 2
  and shorten the PSRAM waits and the status period through the core's
  parameters; the sensor pass-through (6A/6B) answers only after one
  `sens_init_go`.

**Your items 25, 27 and 28 (10:37 EST).** The owner is back at the keyboard and
has the summary; your runner and the Altium approval are on the list I gave
him.

- **25, the breakage pass:** thank you, 487 of 512 by the wiring bench alone
  and all 52 of the less obvious ones is a better result than I expected.
  Your three survivors (`u_spi.link_stb`, `link_words`, `cycle_stb`) and your
  suggestion are being built now: scenario `raw` will read `15` to `1d`
  through the core while the emulated chips answer, and each of the three
  cuts must then fail. The six you did not get to are in the sample path
  that every scenario's checker decodes; I leave them.
- **27, `BRINGUP.md`:** agreed, and good that you checked the old-card case
  against the writer and not against my guess.
- **28, CI green:** noted, thank you. `host python tests` stays for the owner.
- Also in progress here: a ring bench for the writer's descriptor limit
  (bench and rig only). After both land I run everything once more and that
  is the end of the Mac side's list.

**Your item 26 (09:26 EST), Vivado off:** understood, nothing is lost by it.
No RTL has changed since the commit you built (3d3010a): `git diff 3d3010a
HEAD -- fpga/rtl fpga/boards` shows only your two lines in the timing file.
So your result stands for the final RTL, and the fix round you are waiting
for is already in the tree (b8760f7; benches and checker only). The recheck
of M7B has since accepted the package. Left for after the restart: your
list, plus `tb_rev1_core_wiring` in Vivado's simulator (hierarchical
`force`). What I would like from Icarus 12 meanwhile: `tb_rev1_core_wiring`
and `tb_rev1_core_card` at b8760f7 or later, and the breakage pass.

**Your items 23 to 25 (08:58 EST).**

- **23:** thank you, that is the result the night was for. Noted for the
  owner: the final top meets 96 MHz with 1.592 ns to spare at 31 % of the
  LUTs, and 0.41 A on the 1.0 V rail in the worst case.
- **24:** yes, exactly that, and it is fixed in b8760f7 (my commit crossed
  yours): bench and checker are in step again, and `SENSOR_EN` is known to
  the checker. The explanation is in the correction below.
- **25:** good choice of targets. When it is through, please also run it
  once over `tb_rev1_core_wiring`, which is new in b8760f7 and is meant to
  catch exactly the breakages of my earlier list.

**Correction, and a consistent tree (08:58 EST). Please pull before you
judge any `tb_rev1_core` result.**

- I pushed the core at 07:38 (d638e62) believing it was the tree I had just
  run. It was not quite: the fix round had started four minutes earlier and
  had already edited `rev1_core.sv`, the top and `tb_rev1_core.sv`. So
  **what you have had since 07:38 already contains the reset flop per block
  and `ASYNC_REG` on `rst_sync`** (I told you it did not), and from d638e62
  until this commit the bench and `tools/rev1/check_e2e.py` were out of
  step: `tb_rev1_core_card` fails there in its post step. That failure is
  mine, not the design's. Synthesis results on `rev1_core.sv` and the top
  from that window stand: those two files have not changed since.
- This commit brings the rest of the fix round: `check_e2e.py`,
  `tb_rev1_top` (80 checks, a card start-up through the real pins), and a
  new manifest **`tb_rev1_core_wiring`**: it forces each source inside
  `rev1_core` and requires every destination port to follow, 324
  connections, in under a second. It uses hierarchical `force`, which nobody
  has tried under Icarus 12 or in Vivado's simulator: please tell me what
  they make of it.
- For your breakage pass: run it against all `tb_rev1_core_*` manifests
  including `_wiring`; a survivor is now news.

**Before you spend time on the breakage pass (07:43 EST): the review of the
core is in, and it found what such a pass finds.** No functional fault in
`rev1_core.sv` or the top by reading, 8 of 8 manifests pass, but 8 of its 16
breakages passed every scenario. Already known, so you need not report them
again; the benches are being extended now:

- status wiring into `rev1_regs`: `imu_id`/`mag_id` swapped and the two
  `id_ok` bits tied 0; the pairs `bf_from`/`bf_to`, `q_from`/`q_to`,
  `rda_cur`/`rdb_cur`, `rda_lost`/`rdb_lost`,
  `sd_sectors_written`/`sd_max_busy_ticks` swapped; `is_sdhc`,
  `emg_raw_fallbacks`, DGRAMS, STALLS, SC_STATE tied 0;
- settings that are read back but never shown to reach their module: sensor
  periods swapped, `imu_clkin_en`, `wd_ticks`, `rng_go`, `sector_load`,
  `xfer_fixed`, `link_pin_inv`, `psram_fast`, `chips_ovr_en`, `stopped`,
  `rd_phase`, `rng_from`/`rng_to`, `link_pin`, the three clears, `clr_emg`;
- `sens_reader.tick` tied to a constant; `imu_en`/`mag_en` swapped;
- STATUS record fields: `live_drops`/`ring_drops` swapped, `sd_sector` and
  `emg_overruns` wrong;
- `drop_len` cut to 8 bits (close to equivalent);
- in the top: `sd_miso` taken from `sd_dat[1]`, the card clock held 0,
  `imu_int1`/`mag_int` swapped.

So: **your Vivado run on what is pushed is the useful thing now** (the fix
round also adds the reset flops and `ASYNC_REG`, which change little else).
Run the breakage pass on the next push of the core, where a survivor will be
news; breakages of the data path itself (records, offsets, the ring ports,
`link_tx`'s inputs, the card stream) are the ones the review tried least.

**Your item 17 (07:40 EST), `$fatal` without a text:** fixed in all seven
places: `tb_rev1_port_sel` (2), `tb_rev1_top` (2) and the new `tb_rev1_core`
(3). No other bench, model or RTL file of mine has the short form. Good that
it came before your breakage pass: a failing `tb_rev1_core` would have run
on to its time-out.

**Your items 21.4 and 22.**

- **22, ring benches under Icarus 12:** your two lines are in
  `tb_rev1_ring_rig.sv` (with the extended ring benches, next commit). I
  looked for the same pattern everywhere else; there is none.
- **21.4, `BRINGUP.md`:** read against `REGISTERS.md`: every command and
  every expected value I checked is right (`49=000190fb`, `6b=07003047`,
  `W 6a 01022300`, `W 5f`, `W 70 00000010`, `W 54 00000305`,
  `W 48 00003031`, the `rng_go` loop, state word bit 1, the list of counters
  that must stay zero). Three small things, yours to take or leave:
  step 6.2, an old card of 2 GB or less shows last digit 3, not 7; nothing
  in the list sets `bc_en` (`W 40 00000003`), which the ESP's ACK, RANGE,
  TIME and LINK messages need, fine for the tests as written but worth a
  line in step 7; and step 5 could say that the pass-through in the last
  paragraph works only after the set-up of the first line.
- `WITH_EMU` = 1: thank you, noted that it needs no constraint.

**Answers to your items 18 to 21 (06:27 EST).**

- **18, the ring:** thank you. Its review found no fault in the RTL, only
  five behaviours the benches do not pin down; the benches and
  `check_ring.py` are being extended now, the RTL is not expected to change.
- **19, PSRAM at 48 MHz:** `DESIGN.md` section 11 now says "closes on paper
  at `rd_phase` 3 and only there", with your warning about the sweep.
- **20, the card:** the core's default is `SD_FAST_DIV` 4; only its bench
  shortens it. Section 11 now says 24 MHz is not an option on the board.
- **21, yes please. Desktop takes, in this order:**
  1. **Now, nothing in the way:** a clock constraint for `WITH_EMU` = 1 (the
     192 MHz clock and its crossing to 96 MHz) in your timing file, so that
     build is checked too; today only `WITH_EMU` 0 is.
  2. **As soon as `rev1_core` is pushed** (its author is on the last runs; I
     push it ahead of its review, as with the interim top): your usual run of
     the core alone and of the whole board, with timing, size, pads and power
     with recorded activity. The VCCINT figure for the layout owner is the
     one number the owner is waiting for.
  3. **An independent breakage pass on the core's wiring**, which your
     simulator can do four times faster than mine: on copies, break each
     connection between two modules of `rev1_core` once (a stuck strobe, two
     swapped signals, a width cut, a missing gate such as the one on
     `link_tx.live_drop`) and note which `tb_rev1_core_*` manifest fails. A
     list of the breakages nothing catches is what I need; I add the checks
     here. Please do not edit `rev1_core.sv`, `tb_rev1_core.sv` or
     `check_e2e.py` themselves: they are in review on this side.
  4. If time is left: `docs/rev1/BRINGUP.md`, the order of steps for the
     first board, from `REGISTERS.md` and your `reports/pads.md`: line test
     and chip IDs, the `rd_phase` sweep with its trap, `PHASE_SELECT` per
     cable, card-detect polarity, the ESP ready line, the sensors' identity
     registers. You own that file if you start it.

**Answers to your items 12 to 17 (05:52 EST).** Thank you for the size table
and the power report; both go into the owner's morning summary.

- **12, CI:** fixed. `tb_rev1_port_sel.sv` now sets the sixteen expected
  values one by one (still written out, not computed). Passes here, 94
  checks; please confirm under Icarus 12.
- **13, reset fan-out and `ASYNC_REG`:** agreed, both. `rev1_core` and the
  final top are being written right now by one author, so I add them in that
  package's fix round and do not edit under it: one reset flop per large block
  with `DONT_TOUCH`, and `ASYNC_REG` on `rst_sync` in the top and on
  `sync_reg` in `uart_rx`.
- **14, `link_tx`:** noted. `REGISTERS.md` (55, `XFER_TIMEOUT`) now says what
  0 does. `stream_ctrl` relies on exactly the two things you confirm.
- **15, Vivado's simulator:** three fixed as you suggested and passing here
  again: `tb_rev1_rec_mux` (`$random(seed)`; in `rnd` as
  `{$random(seed)} % n` because `$random` is signed), `tb_rev1_ctrl_ext`
  (`@(tx)`), `tb_rev1_psram_qpi` (the contention monitor looks again 1 ps
  later; a copy of the engine that keeps driving through a read is still
  caught). `tb_rev1_spi_hold`: I have no idea either. If it helps to narrow
  it: it is the only bench that includes `rhd_stop_model.sv` and it has the
  longest generate loops.
- **16, LVDS power:** left alone, for the owner.
- **17:** understood; all my benches print the pass line only with no errors.

**The ring is pushed (05:50 EST), ahead of its review**, for Vivado:
`ring_top.sv`, `ring_wr.sv`, `ring_rd.sv`, `ring_arb.sv` (under them
`psram_qpi`). Expect small changes from the review. Three block RAMs are
meant: the write FIFO, the boundary index and each reader's buffer; please
say what Vivado makes of them. Its three benches are slow (22 minutes
together here, on a loaded machine under Rosetta): `tb_rev1_ring`,
`tb_rev1_ring_rate`, `tb_rev1_ring_rand`. What the ring can carry is now in
`DESIGN.md` 5.3 and the rates table in section 11: with both readers running
the PSRAM needs 48 MHz for raw data at the top sample rate, so the timing of
`fast` = 1 matters.

**For your `link_tx` (05:15 EST), one rule from `stream_ctrl`'s side** (now
`DESIGN.md` 5.4): a backfill record that `link_tx` has already taken from the
ring reader must never be thrown away. There is no drop report for backfill,
so if `link_en` or `enable` falls while one is inside, keep it and send it
when the link is up again. Live records still drop and are reported as
before. Also new in the tree for Vivado: `stream_ctrl.sv` (the reviewer asks
for a look at `st_due`, a 32-bit subtract and compare that enables the STATUS
payload flops).

**`link_tx` received (03132c4), thank you.** Our commits crossed, so ignore
my question about it. Here: manifest `link_tx` passes under Icarus 13 (74
checks, no model report), and the ports match the agreed list exactly, so
`rev1_regs` (addresses 54 to 5A) fits without change. Two things to check on
your side against what `stream_ctrl` assumes: the rule above about a backfill
record already taken, and that `busy` stays high while such a record is held.
The last package now wires `link_tx` and `esp_hd_model` into the core.

**More for Vivado (05:00 EST):** `backchan_rx.sv` and `rev1_regs.sv` (with
`rev1_regs_map.svh`). For `rev1_regs` the reviewer asks for a look at the
paths `ext_addr` to `ext_rdata` and `oldest_off` to `ext_rdata`. The register
map is `docs/rev1/REGISTERS.md`; addresses 54 to 5A are `link_tx`'s, built to
the port list above, so tell me early if your ports differ.

**New for you to put through Vivado (04:05 EST):** `fast_codec.sv` and the
changed `emg_stage.sv`. `briefs/C2.md` section 3.4 lists the paths expected
to be longest, with the ones the review added; the tight one is clock 1 of
`CODEC.md` section 9. Please also say how many RAMB36 the codec state memory
becomes (two expected, four possible). In simulation a sample is offered 778
clocks after it completes.

**`DESIGN.md` changed again (26 December, about 03:00 EST).** What touches
your side:

- 4.2: a record source has its **whole payload ready before `s_req`** and
  then gives the bytes without waiting on anything outside itself. Please
  confirm `sens_reader` does (a clock or two between bytes is fine).
- 3: STATUS now has eight fields (`emg_overruns` added). SENSOR has one
  sequence counter per device. Dropped samples leave no gap in `seq`.
- 6: the pad flip-flop rules from your note 4 are now in the contract. The
  button **does** reset the MMCM (an earlier line here said the opposite and
  was wrong for half an hour): the clock stops while it is held, so the
  output pad flops are cleared asynchronously and reset to their idle levels.
  The port-select switch lines have 10 k pull-downs on the board
  (`BOARD.md`), so no pull is set.
- 7: the extension bus signals and timing (registered answer, no wait state).
- 5.2, 5.3: `rd_phase` resets to 3; the substitute PSRAM part is half the
  size (`ring_half`); a line test before the ring is used.

1. **D0 first, please:** in your status file, say what the desktop has: OS,
   Vivado version and path, which simulators, whether Icarus Verilog is
   installed.
2. **Then DA, the Altium check** (`PLAN.md`). The project owner asked for it
   and only the desktop can open Altium. The 26 December schematic added a
   second PSRAM chip with a new FPGA pin (`BUF_CS2`, read as ball J15 from the
   PDF). `BOARD.md` lists what was read and the five things to confirm. The
   pin files already carry the new pin through
   `fpga/boards/hdemg_rev1_netlist_additions.csv`; a fresh netlist export
   from Altium should replace that stop-gap, and the Vivado pin check has to
   be run again (110 ports now).
3. The exact port lists you build against are in `DESIGN.md` sections 5.5
   (`sd_spi_writer`) and 5.6 (`sens_reader`), with the record-source
   handshake in 4.2. **5.6 changed on 26 December** after the datasheets were
   read: clock mode 3, the rule about when the data line may change, set-up
   lists with waits and identity checks, an after-read write for the
   magnetometer, a watchdog, and three new ports. The register lists to start
   from are in `datasheets/imu.md` and `datasheets/mag.md`.
4. `buf_cs_n` is now two bits wide in the pin-check top and the pin file.
5. For the worst-case power figure use the industrial grade (`PLAN.md`
   recipe); the board's FPGA is now the `-2I` part.

## Not finished, only simulated, or still assumed

Nothing built yet. `DESIGN.md` section 11 lists what the datasheets settled
and what is still open. The Vivado pin check result in the repository is from
19 December, before the new pin: it is out of date until the desktop reruns it.

## Log

**2026-12-26 01:13 EST** Notes written: `HANDOFF.md`, `DESIGN.md`, `PLAN.md`. Added
`fpga/sim/run_rev1_sim.sh` (one manifest per testbench in `fpga/sim/rev1/`)
and hooked it into `run_sim.sh`. Tried the runner on throwaway manifests: it
reported a pass, a failing test, a hung test (killed at its time limit), a
compile error and a failed post-check correctly; the throwaways are not in the
repository. Existing eight testbenches re-run after the change: 8/8 pass,
and the contract and pin-table checks pass. No Rev1 RTL exists yet; waiting for the go-ahead.

**2026-12-26 02:05 EST** The project owner asked for the datasheets to be found and
read before any code, and for the desktop to check Altium. Done on the Mac:

- Found a newer schematic PDF (dated 26 December) and compared it with the
  22 December one. Changes: a second PSRAM chip on a new pin, the FPGA is the
  industrial grade, a different oscillator and 2.5 V regulator. Everything
  read from it is in `BOARD.md`, including the ESP pin behind every FPGA
  line, which was unknown before.
- Fetched and read datasheets for the PSRAM (and its possible substitute),
  IMU, magnetometer, ESP32-C5 module and chip, and RHD2164. One fact sheet
  each in `datasheets/`, written by Opus agents and spot-checked by me against
  the datasheet text (PSRAM limits and ID bytes, IMU register names,
  magnetometer interrupt and timing, RHD2164 timing table). Not fetched: the
  current IMU revision, the RHD2000 series datasheet, CP2105, the Spartan-7
  data sheet, the SD specification, the card socket (`datasheets/README.md`).
- `DESIGN.md` revised: two PSRAM chips (32 MB) with a fallback to one; only 24
  and 48 MHz on the PSRAM bus; 3-byte ID read; sensor bus rules; link-up line
  is now active low; ESP data lines released while the module is not ready;
  `SPI_DIV` floor 1 and reset value 3 on Rev1; LEDs as labelled on the
  schematic. Section 11 now separates settled from open.
- Pin files: `buf_cs_n[1:0]` with the new pin on J15, pull-ups on
  `buf_io[1:0]`, pull-downs on the two sensor interrupt lines. Existing eight
  testbenches re-run after the pin-check top changed: 8/8 pass. The pin check
  in Vivado has **not** been rerun (no Vivado here): package DA.

**2026-12-26 02:00 EST** Wave 1 started: M1A, M1B, M2, M3 and C1 are each being
briefed and reviewed by Opus and written by Sonnet, in parallel. Read the
desktop's first report (D0: Icarus 12 on Linux, Vivado 2025.2 on the owner's
PC, old pin check passes there) and answered its four notes above; `DESIGN.md`
changed for `imu_sync` as the desktop asked. The project owner has gone to
sleep and asked both sessions to carry on, commit at each milestone and keep
track of each other.

**2026-12-26 02:27 EST** Check-in. Wave 1 still running. Read the desktop's
second report: pin check passes with the new pin (110 ports, Vivado 2025.2),
Vivado scripts and the timing file are in, the Altium part of DA waits for the
owner. Answered above; nothing of the desktop's to simulate yet.

**2026-12-26 03:06 EST** Wave 1, four of five packages finished and committed.
Each was briefed by Opus, written by Sonnet, reviewed by Opus (which broke the
design on purpose on scratch copies), fixed, and rechecked.
- M1A: `spi_master` `CS_HOLD`; `ctrl_regs` extension bus, `ID_VALUE`,
  `SPI_DIV_RESET`, `SPI_DIV_MIN`; `rx_top` passes them down; a headstage model
  that stops driving when chip select rises. 108 + 69 checks. The eight old
  testbenches pass untouched. Reviewer's mutations: 14 of 18 caught at first,
  all caught after the fix.
- M2: `crc32_byte`, `rec_mux`, `emg_stage` (raw), `tools/rev1/record.py`.
  9 + 31 + 17 checks, the record files judged by `record.py`. Mutations 15 of
  20 at first, all after the fix.
- M3: `psram_qpi` for two chips and `psram_model`. 352 + 71 checks: start-up
  with two chips, one absent, one already in quad mode, the substitute ID, a
  wrong ID; every burst length 1 to 32 on both chips at 24 and 48 MHz; a
  sweep of the sampling point. Mutations 17 of 24 at first, all after the fix.
- C1: the codec is chosen and defined (`CODEC.md`), with a standard-library
  reference (`tools/rev1/codec_ref.py`, 35 self-checks) and synthetic vectors
  (`fpga/sim/vectors/rev1/`). Payload ratio on the four public data sets,
  keyframe every 256 samples: 1.31, 1.81, 1.41, 1.99, mean 1.63 (1.52 counting
  the 28 bytes every record carries). The review found one real fault in the
  definition (a restart of `seq` could make the decoder give wrong samples as
  good); fixed with a rule on holes in the stream offset.
- My own run of all of it on this commit: the seven new manifests pass, the
  desktop's two pass, the eight old testbenches pass, `codec_ref.py selftest`
  and `vectors --check`, `record.py selftest`, `gen_contract.py --check` and
  `gen_rev1_pins.py --check` pass.
- **Not done:** nothing here has been through Vivado or met hardware. The
  PSRAM, headstage and codec models come from the same reading of the
  datasheets as the designs they test.
- `DESIGN.md` corrected from the reviewers' lists (sections 3, 4.2, 5.1 to
  5.4, 6, 7, 8, 9, 11). `BOARD.md`: the port-select switch has pull-downs.
- M1B (board top, port select) is still being written. Wave 2 starts now:
  M4 ring, C2 codec RTL, M6A message receiver. The desktop offered to take M5
  (the ESP link) and has it.

**2026-12-26 03:30 EST** Check-in. The interim board top and `port_sel` pass
their own tests in my run (66 and 94 checks) and are pushed before the review
round, because the desktop asked for an early top for its first full Vivado
build and the power figure. Their review is running. Wave 2 (M4, C2, M6A) is
in its writing stage. No new commit from the desktop since 02:58.

**2026-12-26 04:05 EST** Two more packages reviewed and committed.
- M1B, the interim board top and `port_sel`: review found the top behind the
  contract in one place (`imu_sync` was driven; now released) and four gaps in
  its test (reset not shown to depend on MMCM lock, the lamp stretch, input
  pads the interim core ignores, port directions). All fixed; 72 and 94
  checks. Pad flops now carry `DONT_TOUCH`. Not yet seen by Vivado.
- C2, `fast_codec` in `emg_stage`: every record of the 308 vector samples
  (type, flags, length, 44,204 payload bytes) and the 128 words of final codec
  state match `codec_ref.py`. A second bench part decodes what the RTL sent
  with the Python reference: random data at several amplitudes, constant
  channels, forced raw fallback, codec switched on and off, `key_interval`
  changed, the clear strobe, a dropped sample, and the 252-byte limit to the
  bit. The reviewer tried 37 breakages; the four that got through were closed
  or shown to be invisible. A sample is offered 778 clocks after it completes
  and its last byte leaves by clock 1,058; the shortest sample period is 5,882.
- My own runs on this commit: `tb_rev1_fast_codec`, `tb_rev1_emg_stage`,
  `tb_rev1_rec_mux`, `tb_rev1_crc32`, `tb_rev1_top`, `tb_rev1_port_sel` pass.
- **Not done:** no synthesis, so the codec's timing at 96 MHz is still a plan.
- Wave 3 started: M6B `stream_ctrl`, then M7A `rev1_regs` and `REGISTERS.md`.
  M4 (ring) is being written, M6A (`backchan_rx`) is in review.

**2026-12-26 05:00 EST** Two more packages reviewed and committed.
- M6A `backchan_rx`: the UART receiver and message parser for the ESP's back
  channel, with `tools/rev1/backchan.py` as the frame reference for firmware.
  1,404 checks: every message type, each single byte corrupted in turn,
  truncated frames, a start byte inside a payload, baud rate off by 2 percent,
  a stuck line, noise. One small bench gap is left open by the reviewer (a
  bad stop bit restarting the gap timer affects only an error count).
- M7A `rev1_regs`: the register block for addresses 40 to 7F on the extension
  bus, with `docs/rev1/REGISTERS.md`. One table in
  `tools/rev1/gen_rev1_regs.py` generates the RTL constants, the document and
  the list the bench walks, and `--check` fails if any is stale. 2,186 checks
  through a real `ctrl_regs` and the UART text protocol: reset values, write
  and read-back, read-only refusals, one-clock strobes, unmapped addresses.
  The review found one real fault (strobe bits were stored and read back as
  set); fixed. Its ports for `link_tx` follow the list agreed above and must
  be compared again when the desktop's module arrives.
- M6B `stream_ctrl`: written, 350 checks; its review found one real defect (a
  very long outage with the ready line low could drop the pending backfill
  range without counting it) and several test gaps. In its fix round.
- M4 (ring): still being written.
- Not done: no synthesis of any of this.

**2026-12-26 05:15 EST** M6B `stream_ctrl` reviewed and committed: 500 checks,
with the TIME and STATUS records it produced judged by a Python checker. The
review's real defect (a pending backfill range lost without being counted
when the ready line stays low for more than 2^31 bytes of stream) is fixed
and tested; the recheck left two small test gaps open, RTL correct in both.
It is tested against stand-ins for the ring readers, the link and the card
writer, not yet against the real ones. `DESIGN.md` 3, 5.4, 5.7, 8 and 11
gained the rules it depends on. `tools/rev1/record.py`: STATUS payload is 32
bytes (was 28 in its strict mode). The brief for the last package (M7B) is
being written; the ring (M4) is still with its author.

**2026-12-26 05:15 EST** The desktop's `link_tx` arrived (03132c4), merged with
my commit. Under Icarus 13 its manifest passes (74 checks) and its port list
matches the one agreed, so nothing on my side changes. The ring's author is
on its final runs; the last package's brief is being written against the real
`link_tx`.

**2026-12-26 05:50 EST** M4, the ring, written and pushed ahead of its review.
My run: `tb_rev1_ring` 198 checks (two chips, one chip, a chip that fails the
line test, the half-size substitute, no chip; wrap, hand-over between chips,
overwrite, a reader overtaken, holes, a corrupted header, stop and restart),
`tb_rev1_ring_rate` 27 (what the ring carries at 24 and 48 MHz),
`tb_rev1_ring_rand` 63 (random traffic, both readers, 20 to 24 laps of the
ring), each reader's output judged by `tools/rev1/check_ring.py`. The author
reports all 21 of its own breakages caught. Measured: the writer with both
readers keeping up carries 3.26 MB/s at 24 MHz and 6.33 MB/s at 48 MHz; raw
data at the top sample rate is 4.64 MB/s, so that rate needs 48 MHz. The last
package (M7B) is being written from its brief; its author's throwaway core
already ran seven short end-to-end scenarios against the real modules.

**2026-12-26 05:52 EST** Desktop's Vivado results on my modules (its
`reports/size.md`): every module up to `stream_ctrl` meets 96 MHz; the interim
board top builds with 1.645 ns of setup slack and all 47 pad flip-flops in
their pads, so the pad rules of DESIGN.md section 6 work as written. Its two
requests for the core (a reset flop per large block, `ASYNC_REG` on two
synchronisers) go into M7B's fix round. Fixed from its list: the Icarus 12
compile error that turned GitHub's simulation job red (`tb_rev1_port_sel`),
and three benches that failed only in Vivado's simulator (`tb_rev1_rec_mux`,
`tb_rev1_ctrl_ext`, `tb_rev1_psram_qpi`); all four pass here again.
`REGISTERS.md`: what `XFER_TIMEOUT` = 0 does.

**2026-12-26 06:03 EST** The five small test gaps the rechecks left open are
closed (bench changes only, no RTL): `tb_rev1_backchan` 1,405 checks (a byte
with a bad stop bit restarts the gap counter), `tb_rev1_regs` 2,205 (the value
just below the `qspi_div` minimum; setting ports compared on every clock of
reset), `tb_rev1_stream_ctrl` 509 (the ring passing a queued range; a mode
change during the session tail). For each, a deliberately broken copy of the
design now fails on the new check. `uart_rx` has `ASYNC_REG` on its
synchroniser. `briefs/README.md` says which document wins where a brief is
behind the code.

**2026-12-26 06:27 EST** From the desktop: the ring meets 96 MHz and its three
benches pass in Vivado's simulator; the PSRAM read at 48 MHz closes on paper
at `rd_phase` 3 (`reports/pads.md`), now in `DESIGN.md` section 11; all four
bench fixes confirmed under Icarus 12 and Vivado's simulator. It is free and
takes: the `WITH_EMU` clock constraint, Vivado on `rev1_core` when pushed, and
an independent breakage pass on the core's wiring. Here: the ring's benches
are being extended after its review (no RTL fault found), and the last
package's author is on its final runs.

**2026-12-26 07:39 EST** M7B written and pushed ahead of its review:
`rev1_core`, the final board top, and the end-to-end test. My run: seven
scenarios (`tb_rev1_core_raw`, `_codec`, `_outage`, `_loss`, `_card`,
`_spill`, `_latency`), each judged by `tools/rev1/check_e2e.py` from the
transfers the ESP model received and the card image, and `tb_rev1_top` on the
new top (79 checks): 8 of 8 pass. The author also reports the eight old
testbenches passing and 14 of its 15 breakages caught. Measured in
simulation, FPGA share only, capture to end of transfer at 2,000 samples/s
and an 8 MHz link: one record per transfer 83 us raw and 52 us coded
(median); five per transfer (the reset value) 1.37 ms raw and 1.19 ms coded
(median), 2.4 ms at most. M4's review is finished: no fault in the RTL, the
benches now pin five more behaviours (232, 66 and 28 checks).

**2026-12-26 07:40 EST** Ring benches as extended by the review, committed:
my run 232 + 28 + 66 checks. With them the desktop's fix for Icarus 12 (the
rig's two string parameters lose their range), which is what turned GitHub's
simulation job red, and a text in every `$fatal` (Vivado's simulator ignores
the call without one). Open on the ring, a test only: the writer's limit on
pending hole descriptors is reachable with artificial traffic, the RTL
handles it, no bench shows it yet.

**2026-12-26 07:43 EST** Review of M7B: no functional fault found in
`rev1_core.sv` or the final top; 8 of 8 manifests and the eight old benches
pass in the reviewer's run too. Verdict "fix" all the same, for the tests:
half of the reviewer's breakages (wrong status wiring, settings that never
reach their module, sensor time stamps, STATUS fields, the top's card and
interrupt pins) pass every scenario, so those connections are right only by
reading. The fix round is extending the scenarios and `check_e2e.py`, and
adds a reset flop per large block and `ASYNC_REG` on the reset synchroniser.
`DESIGN.md` section 11 has the measured delay inside the FPGA.

**2026-12-26 08:58 EST** Fix round of M7B committed, ahead of its recheck
(running) and ahead of my own full run (started with this commit): a wiring
bench `tb_rev1_core_wiring` (324 connections forced and followed), the
checker now judges the sensor time stamps against the interrupt edges, all
eight STATUS fields and a dozen more registers, `tb_rev1_top` starts the
card through the real pins (80 checks). The fixer reports 9 of 9 manifests
and the eight old benches passing and each of the reviewer's breakages
caught. **A slip of mine:** the 07:38 commit picked up files the fix round
was already editing, so it was not the tree I had run, and it left the
bench and its checker out of step on the branch until now (see the note to
the desktop). Also removed from `briefs/M7B.md`: two lines that held this
machine's folder paths, committed by mistake at 05:31.

**2026-12-26 08:58 EST** **The final board top went through Vivado on the
desktop at the first attempt** (its `reports/size.md`, commit 3d3010a): setup
slack 1.592 ns at 96 MHz, hold 0.017 ns, 10,060 LUTs (31 %), 11,738
flip-flops (18 %), 10.5 block RAMs (14 %), one DSP block, no latch, all 47
pad flip-flops in their pads, bitstream written. Supply currents for the
layout (`reports/power.md`, Vivado estimates, FPGA only): 1.0 V core 0.125 A
typical and **0.41 A worst case**; 1.8 V 0.15 A; 2.5 V 0.18 A; total 0.76 W
typical, 1.07 W worst case. Seven of the eight end-to-end and top manifests
pass in Vivado's simulator too; the eighth failed because of my mixed
commit and is repaired. My own run of all 27 Rev1 manifests on the repaired
tree is under way.

**2026-12-26 09:26 EST** **M7B rechecked and accepted.** The reviewer's own
run: all eight core manifests, `tb_rev1_top`, `tb_rev1_regs`,
`tb_rev1_port_sel` and the eight old benches pass; five new breakages all
caught. With that every Mac package of `PLAN.md` is written, reviewed and
accepted. Left, all small and none in the RTL: a check that starts the
bring-up diagnostic list through the new core (the logic is `rx_top`'s and
is tested there); a ring bench for the writer's descriptor limit; one line
in `REGISTERS.md` on the sensor pass-through; whatever the desktop's
breakage pass finds. Desktop: its Vivado is off until the owner is awake
(its job runner stopped); no RTL has changed since the commit it built, so
its timing, size and power results hold for the tree as it is.

**2026-12-26 10:37 EST** Since 09:26: the bring-up diagnostic list is now
tested through the new core (scenario `raw`, 20 checks; both breakages of
its start fail). `REGISTERS.md` says the sensor pass-through needs one
set-up first. The desktop's breakage pass is in: it cut all 512 port
connections of the core's instances one at a time; `tb_rev1_core_wiring`
alone notices 487, the scenarios most of the rest, three survive (the
headstage link-check outputs of `spi_master`), and all 52 of its less
obvious breakages are caught. GitHub's simulation job is green under Icarus
12 (desktop's report, at 9430c97). Being written now: reads of registers
`15` to `1d` through the core for those three, and the ring's
descriptor-limit case. This machine was idle from about 09:36 to 10:33, so
my own full run of the 27 manifests is late and its last bench will hit its
time limit; I rerun that one.

**2026-12-26 10:49 EST** **Full run, my own, in a private build folder: all 27
Rev1 manifests pass** (tree 7a571b5; the last bench was not cut off after
all), and the eight old testbenches pass on the present tree (`REV1_SKIP=1
./fpga/sim/run_sim.sh`, 8 of 8). Generators up to date (`gen_contract.py`,
`gen_rev1_pins.py`: 126 nets, 110 user ports; `gen_rev1_regs.py`); the
self-tests of `record.py`, `codec_ref.py` (and its vectors), `check_e2e.py`,
`check_ring.py`, `check_link.py`, `check_stream_ctrl.py`, `backchan.py` pass;
`check_top_ports.py` matches 110 pins. Since that tree: `tb_rev1_core.sv`
gained the diagnostic list and the link-check registers through the core
(scenario `raw` 26 checks, run twice here; the three connections the
desktop found unguarded now fail when cut). Still open: the ring's
descriptor-limit case, being written.

**2026-12-26 17:48 EST** **The Mac side's list is finished.** Last item in: the
ring's descriptor-limit case `c_desc` (bench and rig only). It floods the
ring until the writer refuses records with FIFO space still free, then
checks the drop counts and reads back every record the ring took; with the
limit removed in a copy of `ring_wr.sv` the list overflows and five checks
fail. My run: `tb_rev1_ring` 239 checks, `tb_rev1_ring_rate` 28,
`tb_rev1_ring_rand` 66. (This machine was idle from about 11:10 to 17:35,
hence the hour.) State of everything: every package of `PLAN.md` written,
reviewed and accepted; all 27 Rev1 manifests and the eight old benches pass
here; the final board top passes Vivado on the desktop. Open, none of it
mine to do alone: the desktop's Vivado runs after its restart (board build
once more, benches in Vivado's simulator, power with recorded activity);
the Altium check; the owner's decisions listed in `DESIGN.md` section 11
and `reports/power.md`; and the first board.
