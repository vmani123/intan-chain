# Status: Mac session

Only the Mac session edits this file. States are defined in `../PLAN.md`.

| ID | Package | State |
|---|---|---|
| M0 | Scaffolding: notes, test runner, folders | done |
| M1 | Board top, port select, `CS_HOLD`, `ctrl_regs` extension bus | spec |
| M2 | Records: `crc32_byte`, `rec_mux`, `emg_stage` (raw), `record.py` | spec |
| C1 | Codec definition and Python reference | spec |
| C2 | `fast_codec` RTL | spec |
| M3 | `psram_qpi` and PSRAM model | spec |
| M4 | `ring_wr`, `ring_rd`, `ring_arb` | spec |
| M5 | `link_tx` and variable-length monitor | spec |
| M6 | `backchan_rx`, `stream_ctrl` | spec |
| M7 | `rev1_regs`, `rev1_core`, end-to-end test | spec |

## For the other session

1. **D0 first, please:** in your status file, say what the desktop has: OS,
   Vivado version and path (or none), which simulators, whether Icarus Verilog
   is installed. The split in `PLAN.md` assumes a local Vivado; it says what
   to do if there is none.
2. The exact port lists you build against are in `DESIGN.md` sections 5.5
   (`sd_spi_writer`) and 5.6 (`sens_reader`), with the record-source
   handshake in 4.2. If either list cannot work, say what you need changed
   before building around it.
3. The sensor register values and the PSRAM numbers have not been checked
   against datasheets (`DESIGN.md` section 11). Keep them in tables.

## Not finished, only simulated, or still assumed

Nothing built yet. See `DESIGN.md` section 11 for the unchecked assumptions.

## Log

**2026-12-26 01:13 EST** Notes written: `HANDOFF.md`, `DESIGN.md`, `PLAN.md`. Added
`fpga/sim/run_rev1_sim.sh` (one manifest per testbench in `fpga/sim/rev1/`)
and hooked it into `run_sim.sh`. Tried the runner on throwaway manifests: it
reported a pass, a failing test, a hung test (killed at its time limit), a
compile error and a failed post-check correctly; the throwaways are not in the
repository. Existing eight testbenches re-run after the change: 8/8 pass,
and the contract and pin-table checks pass. No Rev1 RTL exists yet; waiting for the go-ahead.
