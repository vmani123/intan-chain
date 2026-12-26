# Rev1 FPGA work packages

What gets built, by whom, in what order, and what "done" means for each.
`DESIGN.md` is the contract these build against. **The Mac session owns this
file**; each session records progress in its own status file
(`status/mac.md`, `status/desktop.md`), not here.

## States

Every module moves through these, and the owner's status file says where it is:

| State | Meaning |
|---|---|
| `spec` | contract written, nothing built |
| `impl` | being written |
| `sim-pass` | its testbench passes in Icarus, and the test has been shown to fail when the design is broken on purpose |
| `reviewed` | a second, stronger model has checked it against the contract and its findings are fixed |
| `open-for-vivado` | the owner has stopped editing it; the desktop session may fix synthesis and timing problems in it directly |
| `vivado-clean` | synthesises with no errors or critical warnings, meets 96 MHz, size recorded |

Until a module is `open-for-vivado`, only its owner edits it. Problems found in
someone else's module go in your own status file under **For the other
session**, with file, line, what is wrong and a suggested fix.

## Mac session

| ID | Package | Depends on | Done when |
|---|---|---|---|
| M0 | Scaffolding: notes, `run_rev1_sim.sh`, folders | — | **done** |
| M1 | Board top `hdemg_rev1_top`, port select, `CS_HOLD` in `spi_master`, `ctrl_regs` extension bus and parameters (`SPI_DIV` floor and reset value) | — | The 8 existing testbenches still pass untouched. New test drives emulated chips on each of the 4 ports through the LVDS stubs: the selected port carries data, the other three sit idle. A chip model that stops driving when chip select rises decodes module B at two phases with `CS_HOLD` = 2 and at one with 1. A write of 0 to `SPI_DIV` reads back 1 on Rev1 and 0 on the Arty build |
| M2 | Records: `crc32_byte`, `rec_mux`, `emg_stage` (raw only), `tools/rev1/record.py` | — | Records from the RTL parse in Python: magic, lengths, CRC, contiguous offsets, per-class sequence. Four sources contending never corrupt or reorder a record |
| C1 | Codec definition: measure candidates in Python on the four local data sets, pick one, write `docs/rev1/CODEC.md`, `tools/rev1/codec_ref.py` (encoder and decoder) and test vectors | — | Ratio table per data set against the block codec; round-trip bit-exact; decoder recovers after any lost record at the next keyframe; integer-only; fits 8 clocks per channel |
| C2 | `fast_codec` RTL, wired into `emg_stage` | C1, M2 | Byte-identical to `codec_ref.py` on the committed vectors; never emits more than 252 bytes; falls back to RAW16 correctly |
| M3 | `psram_qpi` and `fpga/sim/models/psram_model.sv` (two chips; `DESIGN.md` 5.2, `datasheets/psram.md`) | — | Start-up on two chips, with one absent, and with one left in quad mode; bursts of every length 1–`BURST_MAX` on each chip at 24 and 48 MHz, data read back equals data written; the model reports chip select held too long or released too briefly, page wraps, both chips selected, and data sampled outside its valid window, and a deliberately broken engine trips each report |
| M4 | `ring_wr`, `ring_rd`, `ring_arb` | M2, M3 | With a small ring on two chips, and again on one: wrap, the hand-over between chips, overwrite, a reader overtaken by the writer, holes left by dropped records, a corrupted header. The reader's output is always whole valid records in increasing offset order and `lost_bytes` accounts for every skipped byte |
| M5 | `link_tx` and a monitor for variable-length transfers | M2 | Transfers hold whole records only; `t_tx` is patched in every record and the CRC still checks with it zeroed; live records overtake backfill; with the ready line held low the live path drops and reports exactly the records it dropped |
| M6 | `backchan_rx`, `stream_ctrl` | M4, M5 | Random outages of the ready line: every record reaches the monitor at least once, live or backfilled, as long as the outage fits in the ring. Bad CRC and truncated messages are ignored and counted |
| M7 | `rev1_regs`, `rev1_core`, end-to-end test, `REGISTERS.md` | all above, D1, D2 | Emulated headstage to transfers out, decoded by Python: no missing, duplicated or damaged record across codec on/off, an outage and a card recording. Every setting reachable over the UART model |

Order: M1, M2, M3, C1 start together. Then M4, M5, C2. Then M6. Then M7.

**26 December:** M5 (`link_tx`) moved to the desktop session at its offer; the
port list agreed for it is in `status/mac.md`. M6 is split: M6A `backchan_rx`
(with wave 2), M6B `stream_ctrl` (after M4 and M5).

## Desktop session

| ID | Package | Depends on | Done when |
|---|---|---|---|
| D0 | Say what the machine has: OS, Vivado version and where, simulators, whether Icarus is installed | — | First entry in `status/desktop.md` |
| DA | **Altium check** (the owner asked for this; only the desktop can do it). In Altium Designer or Altium 365, open the current board project and: (1) export the FPGA's pin-to-net table and replace `fpga/boards/hdemg_rev1_netlist_pins.csv` with it, same eight columns; run `python3 tools/gen_rev1_pins.py`; delete from `hdemg_rev1_netlist_additions.csv` any row the script says the export now carries; (2) run the pin check in the local Vivado (`fpga/vivado/pincheck_rev1.tcl`) and commit its result file; (3) answer the five questions at the end of `BOARD.md`; (4) say which project revision or date you read, whether the board is routed, and note any open comment in Altium 365 that touches an FPGA pin | D0 | Pin check passes with 110 ports; answers in `status/desktop.md`. Any pin that differs from `BOARD.md` is reported at the top of the status file |
| D1 | `sd_spi_writer` and `fpga/sim/models/sd_card_model.sv` | — | Against the card model: start-up for a block-addressed card, refusal of a small card, a session header, multi-sector writes with random busy times up to 250 ms, sector contents equal the bytes fed in, stop pads with zeros. The model objects to bad command order and to data sent while it is busy |
| D2 | `sens_reader`, `sens_script.svh`, and chip models (`DESIGN.md` 5.6, `datasheets/imu.md`, `mag.md`) | — | Set-up lists run, with their waits and identity checks; readings arrive as SENSOR records with the right device and `t_cap`; the two devices never overlap on the shared pins; the models report any data-line edge while the clock is high, and a wrong clock mode; the magnetometer model holds its interrupt until it is cleared, and sampling carries on; a lost interrupt is recovered by the watchdog and counted; pass-through reads and writes a register; a reading that arrives while one is waiting is counted, not lost silently |
| D3 | Vivado scripts: `fpga/vivado/ooc_rev1.tcl` (one module, out of context, 96 MHz: size and timing) and `fpga/vivado/build_rev1.tcl` (the whole board top with both XDC files: size, timing, DRC, bitstream) | D0 | `ooc_rev1.tcl` runs on an existing module (try `spi_master`); `build_rev1.tcl` runs on `hdemg_rev1_pincheck_top` until the real top exists |
| D4 | `fpga/boards/hdemg_rev1_timing.xdc`: false paths for the synchronised inputs, anything else Vivado needs. The pin XDC is generated; do not edit it | D3 | Full build has no unconstrained-path surprises |
| D5 | Check every module that reaches `sim-pass` on either side: out-of-context synthesis, record LUTs, flip-flops, block RAMs and worst slack in `docs/rev1/reports/size.md` | D3 | A row per module; anything that fails synthesis or misses 96 MHz is reported or, if `open-for-vivado`, fixed |
| D6 | Power: `report_power` on the full design, typical and worst case, and the core-supply (VCCINT) current from each | M7 or the fullest design available | `docs/rev1/reports/power.md` with both numbers and what was in the design when it was measured. The layout owner is waiting on this |
| D7 | Run the testbenches in Vivado's simulator as well | D0 | Differences between the two simulators listed. Icarus accepts things Vivado does not |

Order: D0 and DA first, then D1, D2 and D3 together, then D4–D7 as modules
arrive. Read `datasheets/mag.md`, `imu.md` and `BOARD.md` before D1 and D2.

If there is no Vivado on the desktop: do D0, D1, D2, say so, and then take M3
(`psram_qpi` and its model) from the Mac list by writing "taking M3" in your
status file **before** starting.

## Recipes

Run one Rev1 testbench, or all of them:

```
./fpga/sim/run_rev1_sim.sh rec_mux
./fpga/sim/run_rev1_sim.sh
./fpga/sim/run_sim.sh            # the 8 existing ones, then every Rev1 one
```

Power, typical then worst case (Tcl, after `route_design`):

```
report_power -file power_typ.rpt
set_operating_conditions -grade industrial -process maximum -junction_temp 100
report_power -file power_max.rpt
```

The core-supply figure is the `Vccint` row of the power-supply table. The
board's FPGA is the industrial grade (`-2I`), whose junction limit is 100 °C.

The existing pin check is the model for a batch script: see
`fpga/vivado/pincheck_rev1.tcl` (part `xc7s50csga324-2`, non-project flow,
exits non-zero on failure).

## Not in this effort

- ESP32 firmware and PC software. `DESIGN.md` section 8 records what the FPGA
  will expect of them.
- Reading old data back from the card over the radio.
- A file system on the card.
- The SDIO alternative to the QSPI link.
- Locking the IMU's sampling to the EMG clock (readings are timestamped).
- Anything on the GPIO header.
