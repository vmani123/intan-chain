# Status: Mac session

Only the Mac session edits this file. States are defined in `../PLAN.md`.

| ID | Package | State |
|---|---|---|
| M0 | Scaffolding: notes, test runner, folders | done |
| M1 | Board top, port select, `CS_HOLD`, `ctrl_regs` extension bus (built as M1A: changes to existing files; M1B: top and port select) | impl |
| M2 | Records: `crc32_byte`, `rec_mux`, `emg_stage` (raw), `record.py` | impl |
| C1 | Codec definition and Python reference | impl |
| C2 | `fast_codec` RTL | spec |
| M3 | `psram_qpi` and PSRAM model | impl |
| M4 | `ring_wr`, `ring_rd`, `ring_arb` | spec |
| M5 | `link_tx` and variable-length monitor | spec |
| M6 | `backchan_rx`, `stream_ctrl` | spec |
| M7 | `rev1_regs`, `rev1_core`, end-to-end test | spec |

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
