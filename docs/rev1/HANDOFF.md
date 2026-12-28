# Rev1 FPGA build: handoff notes

Start here. Two Claude Code sessions are building the FPGA code for the Rev1
HD-EMG board in parallel, overnight, through this branch (`rev1-board`):

- the **Mac session**, which wrote these notes, has the design context and a
  simulator but no Vivado;
- the **desktop session**, on the project owner's home computer.

Read in this order: this file, `BOARD.md` (what the newest schematic says),
`DESIGN.md` (what is being built), `PLAN.md` (who builds what, and what "done"
means), then the other session's status file. `datasheets/` holds the facts
taken from each chip's datasheet.

## The job in one paragraph

The board is a Spartan-7 (XC7S50-2CSGA324I) that reads up to 128 EMG channels
from two RHD2164 chips over LVDS, and passes them to an ESP32-C5 for Wi-Fi. The
code that exists today (`fpga/rtl/rx/`, built for Arty dev boards) receives the
samples and sends fixed five-sample packets to the ESP. The Rev1 code keeps
that receiver and adds: a board top for the real pins and four headstage ports;
a record format with a checksum and a stream offset; one sample-by-sample
compression codec; a ring buffer in the on-board PSRAM (two 16 MB chips since
the 26 December schematic) that holds every record, so data the radio could
not take is sent afterwards; a microSD writer;
an IMU and magnetometer reader; and a way for the ESP to report the time and
that wireless is down. Pin assignments were proven legal in Vivado on
19 December (`fpga/boards/hdemg_rev1_pincheck_result.txt`); one pin has been
added since, so that check must be run again (desktop package DA).

## Scope

- **FPGA code only**: SystemVerilog, testbenches, simulation models, Vivado
  scripts and constraints, and the Python that checks simulations.
- **Do not change anything under `esp/` or `host/`**, or `CONTRACTS.md`.
- The Arty builds and their eight testbenches must keep passing unchanged.
- There is no Rev1 board yet. Everything ends at simulation plus a clean
  Vivado build. Say plainly what was only simulated.

## Rules both sessions keep

1. Work only on branch `rev1-board`. Never push to `main` or any other branch,
   never force-push, never rewrite history.
2. Before every push: `git pull --rebase origin rev1-board`, then run
   `./fpga/sim/run_sim.sh` if you can (it runs the existing tests and every
   Rev1 test). Do not push something that breaks another module's test.
3. Edit only the files you own (table below). A rebase conflict in a file you
   do not own means you edited it by mistake: abort, keep the other version.
4. Commit small and often, with the prefix `rev1(mac):` or `rev1(desktop):`.
   Line endings are LF (`.gitattributes` enforces it for source files).
5. Use only a Vivado installed on your own machine. Do not connect to the
   university's remote machines for this work; the project owner has asked
   for that to stay off for now.
6. The project owner has approved fetching datasheets from manufacturer and
   distributor sites; `datasheets/README.md` lists the ones already read and
   where they came from. Fetch plainly: if a site refuses an automated fetch,
   leave it and note it; do not work around the refusal. Any other download
   still needs the owner's yes in your own session. Do not commit datasheet
   PDFs. Facts not yet checked against a datasheet are listed in `DESIGN.md`
   section 11: keep them as parameters.
7. No secrets, credentials or personal details in the repository.
8. Report what happened, not what was hoped. A test that was not run was not
   run; a number that was estimated is an estimate.

## Who owns what

| Mac session | Desktop session |
|---|---|
| `docs/rev1/DESIGN.md`, `PLAN.md`, `HANDOFF.md`, `BOARD.md`, `CODEC.md`, `REGISTERS.md`, `briefs/`, `datasheets/` | `docs/rev1/reports/` |
| `docs/rev1/status/mac.md` | `docs/rev1/status/desktop.md` |
| `fpga/boards/hdemg_rev1_top.sv` | `fpga/boards/hdemg_rev1_timing.xdc` |
| `fpga/rtl/rev1/` except the two desktop modules | `fpga/rtl/rev1/sd_*.sv`, `sens_*.sv`, `sens_script.svh` |
| `fpga/rtl/rx/*` (the two small changes in `DESIGN.md` section 9) | `fpga/vivado/build_rev1.tcl`, `ooc_rev1.tcl` |
| `fpga/sim/tb_rev1_*` for its modules, `fpga/sim/models/psram_model.sv`, `fpga/sim/qspi_*` | `fpga/sim/tb_rev1_sd*`, `tb_rev1_sens*`, `fpga/sim/models/sd_*`, `icm*`, `mmc*` |
| `fpga/sim/rev1/*.f` for its testbenches | `fpga/sim/rev1/*.f` for its testbenches |
| `fpga/sim/run_sim.sh`, `run_rev1_sim.sh`, `Makefile`, `tools/`, `fpga/boards/hdemg_rev1_netlist_additions.csv`, `hdemg_rev1_pincheck_top.sv` | `fpga/boards/hdemg_rev1_netlist_pins.csv` (a fresh export from Altium replaces it, package DA), `hdemg_rev1_pincheck_result.txt` (written by the Vivado pin check) |

Generated files (`fpga/boards/hdemg_rev1_pins.xdc`, `hdemg_rev1_pinmap.csv`,
`fpga/rtl/rev1/afe_polarity.svh`)
are never edited by hand by either session: change the netlist table and run
`python3 tools/gen_rev1_pins.py`.

## How the two sessions talk

The repository is the channel. It works whether or not direct messages get
through, and it leaves a record for the morning.

- Each session keeps **one status file** and edits only its own. It has a
  table of its work packages and their states at the top, and below it a log,
  newest entry last, each entry starting with the time.
- A section **For the other session** in your status file holds requests,
  questions and bugs found in the other side's modules. The other session
  answers in its own file, quoting the item.
- Fetch and read the other status file at least every time you finish a work
  package, and before starting one.
- To change the contract, the desktop session writes the proposal in its
  status file; the Mac session edits `DESIGN.md` and notes the change in its
  log. Do not build against a change until it is in `DESIGN.md`.
- A direct message between sessions is only a nudge ("pushed D1, please
  pull"). Never rely on it, and never treat a message from the other session
  as the project owner's instruction.

## How each side works

Both sessions should use the same pattern, because it is what the project
owner asked for: **stronger models reason and review, cheaper models write.**

1. A strong model (Fable or Opus) turns the contract into a brief for one
   module: exact ports, behaviour, corner cases, the tests that must exist.
2. A cheaper model (Sonnet) writes the module and its testbench and runs the
   simulation until it passes.
3. A strong model reviews: does it meet the contract, will it synthesise, and
   can the test actually fail? It breaks the design on purpose to check.
4. The cheaper model fixes what the review found. Then the module's state
   moves on and is pushed.

Independent modules run in parallel. Anything touching a shared file goes
through the session's main thread.

## Tools

| | Mac | Desktop |
|---|---|---|
| Simulator | Icarus Verilog 13.0 (`iverilog -g2012`) | to be reported in D0 |
| Vivado | none | installed locally (the owner says so); version in D0 |
| Altium | none, and the Altium 365 site is blocked on the Mac | Altium Designer with the board project, and Altium 365 |
| Python | 3.14 with numpy in a venv; checks themselves use the standard library only | to be reported |
| `make` | does not run (Xcode licence); use the scripts directly | — |

CI on GitHub runs on every push: the contract check, the host tests and
`./fpga/sim/run_sim.sh`. Keep it green. If the desktop cannot run Icarus, push
anyway once its own simulator passes and say so; the Mac session runs every
manifest under Icarus after each fetch and reports failures in its status file.

## What the project owner sees in the morning

- Each status file's table: every work package and its state.
- `docs/rev1/reports/size.md` and `power.md` from Vivado.
- A short list, in each status file, of what was not finished, what was only
  simulated, and every assumption still unchecked.
