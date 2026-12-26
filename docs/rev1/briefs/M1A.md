# Brief M1A: chip-select hold, register extension bus, SPI_DIV floor

## 1. Purpose

Three small changes to the existing receiver so the Rev1 board can use it: hold
chip select one SPI tick longer, let another module answer registers `40`-`7F`,
and refuse an `SPI_DIV` the headstage chip cannot run at. Every new parameter
defaults to today's behaviour, so the Arty builds and their eight testbenches
see no difference. A chip model that stops driving MISO when chip select rises
is added, because the on-chip emulator keeps driving and hides review item H1.

Sources: `DESIGN.md` 7, 9, 10; `datasheets/rhd2164.md`; `CONTRACTS.md` 4 and 6.

The numbers in section 5 marked **(measured)** came from throwaway copies of
the changed files and a throwaway model, run in Icarus 13. They are what a
correct build gives. If yours differ, find out why; do not edit the
expected value to match.

## 2. Files

| File | Change |
|---|---|
| `fpga/rtl/rx/spi_master.sv` | edit |
| `fpga/rtl/rx/ctrl_regs.sv` | edit |
| `fpga/rtl/rx/rx_top.sv` | edit |
| `fpga/sim/models/rhd_stop_model.sv` | new |
| `fpga/sim/tb_rev1_spi_hold.sv` | new |
| `fpga/sim/tb_rev1_ctrl_ext.sv` | new |
| `fpga/sim/rev1/tb_rev1_spi_hold.f` | new |
| `fpga/sim/rev1/tb_rev1_ctrl_ext.f` | new |

Nothing else. In particular the eight existing testbenches, `run_sim.sh`,
`miso_phase_select.sv` and everything under `fpga/boards/` stay as they are.

## 3. Modules

### 3.1 `spi_master.sv`

**Add one parameter**, last in the list, after `TAPS`. No port changes.

```systemverilog
    parameter int TAPS       = 78,
    // SPI ticks from the last SCLK fall of a command to chip select rising.
    // 1 is the original timing. Rev1 uses 2.
    parameter int CS_HOLD    = 1
```

**Change one constant:**

```systemverilog
    localparam int CS_HIGH_TICK = SCLK_TICKS + CS_HOLD;      // 65, or 66 on Rev1
```

`T_CS_HIGH` follows from it, and `cs_n <= (tick >= T_CS_HIGH)` is unchanged.

**Add one check** to the existing `initial` block inside
`synthesis translate_off`: `$fatal` if `CS_HOLD < 1` or `TAIL - CS_HOLD < 15`.
Fifteen ticks is the 154 ns tCSOFF minimum at `SPI_DIV` 0 (14.8 ticks, rounded
up). With `TAIL` = 20 the legal range is 1 to 5.

**What depends on that tick, and what does not** (tick numbers within a
command; a "tick t" output is visible after the clock edge that executes t):

| Event | Tick | `CS_HOLD` 1 | `CS_HOLD` 2 |
|---|---|---|---|
| CS falls | 0 | 0 | 0 |
| first SCLK rise | 2 | 2 | 2 |
| last SCLK fall | 64 | 64 | 64 |
| CS rises | 64 + `CS_HOLD` | 65 | 66 |
| CS low for | 64 + `CS_HOLD` ticks | 65 | 66 |
| CS high for | 20 - `CS_HOLD` ticks | 19 | 18 |
| capture | 2..79 | same | same |
| hold copy, emits | 80..83 | same | same |
| command length | 84 | same | same |

So `TAIL`, `CMD_TICKS`, `CAP_*`, `EMIT_*`, `TAPS`, `TW`, the idle branch, every
strobe and the reset values stay exactly as they are. Do not lengthen `TAIL`.
All bus registers still reset to CS high, SCLK 0, MOSI 0.

**Comments to update in the header:** the "tick >= 65" line (now
"64 + `CS_HOLD`", 19 ticks = 198 ns at the default, 18 = 187.5 ns at 2), and a
short paragraph "CS_HOLD" saying: module B's last bit goes out on the last SCLK
fall and the datasheet samples it at CS rising (p. 10); tCS2 is at least
20.8 ns (p. 11); one tick gives that bit half the time of every other bit, two
ticks make it equal; the emulator hides the difference, the stop model shows it.

### 3.2 `ctrl_regs.sv`

**Parameters** (complete list):

```systemverilog
module ctrl_regs #(
    parameter int          CAP_TAPS      = 78,            // raw taps per CS cycle, at most 96
    parameter logic [31:0] ID_VALUE      = 32'h1C10_0002, // what register 1F reads
    parameter int          SPI_DIV_RESET = 0,             // SPI_DIV after reset
    parameter int          SPI_DIV_MIN   = 0,             // smaller writes store this instead
    parameter bit          EXT_EN        = 1'b0           // 1: 40..7F go to the extension bus
) (
```

**Ports**: every existing port keeps its name, width and position. Append after
`diag_raw1` (which gains a comma):

```systemverilog
    // Extension bus: registers 40..7F, answered by another module.
    output logic        ext_wr,     // one clock: write ext_wdata to ext_addr
    output logic        ext_rd,     // one clock: read ext_addr
    output logic [7:0]  ext_addr,   // valid with the strobe, always in 40..7F
    output logic [31:0] ext_wdata,  // valid with ext_wr
    input  wire         ext_ack,    // sampled on the clock after the strobe: 1 = accepted
    input  wire  [31:0] ext_rdata   // sampled with ext_ack after a read
```

`tb_ctrl_regs.sv` leaves these six unconnected (`ext_ack` floats at z) and must
still pass. Do not give the inputs default values.

| Reset value | |
|---|---|
| `ext_wr`, `ext_rd` | 0 (cleared every clock at the top of the process, like the other strobes) |
| `ext_addr` | `8'h40` |
| `ext_wdata` | 0 |
| `spi_div` | `32'(SPI_DIV_RESET)` |
| all others | as today |

**Constants.** Remove `localparam ID`; address `1F` returns `ID_VALUE`.

**`SPI_DIV` write** (address `04`), all 32 bits compared, unsigned:
above 15 stores 15; below `SPI_DIV_MIN` stores `SPI_DIV_MIN`; otherwise the
value. The answer is `ok` in all three cases. Keep both operands unsigned: with
`SPI_DIV_MIN` = 0 the low compare must be false for every value.

**Elaboration check** (`synthesis translate_off`, `$fatal`): need
`0 <= SPI_DIV_MIN <= SPI_DIV_RESET <= 15`.

**Which lines use the bus.** A line goes to the bus when `EXT_EN` is 1, the
line parsed correctly (`op_r` or `op_w`) and `addr_q[7:6] == 2'b01`. A
malformed line never strobes. With `EXT_EN` = 0 this condition is constant 0:
the strobes never fire and `40`-`7F` fall to the existing `err` branch.

**Timing.** E0 is the clock edge that executes `T_EXEC`.

| Edge | `ctrl_regs` | Responder |
|---|---|---|
| E0 | raises `ext_rd` or `ext_wr`, loads `ext_addr`, `ext_wdata`; goes to `T_EXT_W` | - |
| E1 | drops the strobe; goes to `T_EXT_A` | sees the strobe; registers `ext_ack`, `ext_rdata`; does the write |
| E2 | samples `ext_ack`, `ext_rdata`; builds the reply; goes to `T_SEND` | may drop `ext_ack` |

```
clock edge     E0    E1    E2
strobe       __/-----\_________
ext_ack      ________/-----\___      needed only at E2; ignored at all others
state        EXEC |EXT_W|EXT_A| SEND
```

- `ext_ack` is a **registered** answer. A combinational one, high only while the
  strobe is high, is gone at E2 and reads as an error. Say this in the port
  comment: `rev1_regs` (package M7) is written against it.
- There is no wait: the answer is taken at E2 or not at all.
- `ext_addr` and `ext_wdata` load only with a strobe and hold until the next
  one. That keeps `ext_addr` inside `40`-`7F` at all times.
- Never both strobes at once. Each good line gives exactly one strobe.

**Reply.** Same bytes as for an own register: read with ack `"aa=vvvvvvvv\n"`
(12 bytes, lowercase), write with ack `"ok\n"`, no ack `"err\n"`. The
responder must leave `ext_ack` at 0 for a write to a read-only address, so it
answers `err` as `ctrl_regs`' own read-only registers do.

**State machine.** `tstate` grows from 2 to 3 bits:

```
T_IDLE -> T_EXEC -> (own register, error, or EXT_EN=0) build reply -> T_SEND <-> T_WAIT -> T_IDLE
              \-> (extension line) T_EXT_W -> T_EXT_A build reply -> T_SEND
```

- Keep one copy of the reply-building code. Run it in `T_EXEC` for a line that
  does not use the bus, and in `T_EXT_A`. In `T_EXT_A` take read-ok and write-ok
  from `ext_ack` and the data from `ext_rdata`; in `T_EXEC` take them from
  `raddr_ok`, `waddr_ok` and `rdata` as today. The own-register write `case`
  does nothing in `T_EXT_A`, since no own address is in `40`-`7F`.
- The final branch is a bare `else` meaning `T_WAIT`. With new states, put the
  two new branches before it. Unused encodings must not hang: they fall into the
  final branch, which returns to `T_IDLE` through `T_WAIT`/`T_SEND`.
- An own-register or error line takes the same number of clocks as today.
- Characters that arrive while a line is executing or being answered are
  ignored, as today.

**Header comment:** add the extension bus and the `SPI_DIV` floor, with the
reason for the floor: `SPI_DIV` 0 gives 875 ns per conversion, the chip needs
950 ns (tCYCLE, p. 11). Correct "Writable registers are 00-04 and 20-23" to
mention the bus.

### 3.3 `rx_top.sv`

Append four parameters after `HAS_EMU`. No port changes.

```systemverilog
    parameter bit          HAS_EMU       = 1'b0,          // existing
    parameter int          CS_HOLD       = 1,             // to spi_master; Rev1 uses 2
    parameter logic [31:0] ID_VALUE      = 32'h1C10_0002, // to ctrl_regs
    parameter int          SPI_DIV_RESET = 0,             // to ctrl_regs
    parameter int          SPI_DIV_MIN   = 0              // to ctrl_regs
```

- `u_spi`: add `.CS_HOLD(CS_HOLD)`.
- `u_ctrl`: add `.ID_VALUE`, `.SPI_DIV_RESET`, `.SPI_DIV_MIN` and
  `.EXT_EN(1'b0)`; connect `.ext_wr()`, `.ext_rd()`, `.ext_addr()`,
  `.ext_wdata()`, `.ext_ack(1'b0)`, `.ext_rdata(32'd0)`.
- Nothing else. The three board tops name their parameters, so they need no edit.
- One header line: `rx_top` ties the bus off; `rev1_core` is what uses it.

### 3.4 `rhd_stop_model.sv` (simulation only)

One headstage chip on one MISO line. Start the file with
`` `timescale 1ns/1ps `` (it uses real delays), then `default_nettype none`.

```systemverilog
module rhd_stop_model #(
    parameter int  CHIP    = 0,      // 0 or 1: changes the data, so swapped lines show
    parameter real T_MISO  = 12.0,   // ns, clock edge to valid data: the datasheet maximum
    parameter int  VERBOSE = 0       // 1: print each breach as it happens
) (
    input  wire        cs_n,
    input  wire        sclk,
    input  wire        mosi,
    input  wire        clr,          // rising edge: zero breach and n_cmd
    output wire        miso,         // x whenever the datasheet promises nothing
    output reg  [31:0] n_cmd,        // whole 16-bit commands taken since clr
    output reg  [8:0]  breach        // sticky, one bit per rule
);
```

**MISO.** At each of these moments MISO becomes `x` at once:

- CS falls: `x` until the first bit is valid (the "ignore" bit);
- each SCLK rise while CS is low: `x`, then `T_MISO` later the next module A
  bit, most significant first;
- each SCLK fall while CS is low: `x`, then `T_MISO` later the next module B bit;
- CS rises: `x`, and any bit still on its way is **cancelled**. This is the
  point of the model.

The immediate `x` is deliberate. The datasheet gives no minimum hold after a
clock edge or after CS rises, so the model promises none.

A simple way to get the cancelling right: an edge counter `seq`, a delayed copy
`seq_out <= #(T_MISO) seq` loaded with the bit, and
`miso = (cs_n === 0 && seq_out == seq) ? bit : x`. CS falling also steps `seq`.

**Commands.** MOSI is shifted in on SCLK rises. On CS rising, a transfer with
exactly 16 rises is a command: `n_cmd` steps and its result enters a two-deep
pipeline, so it is sent two CS cycles later. The pipeline starts at zero.

| Command | Result, module m (0 = A, 1 = B) |
|---|---|
| `00cccccc xxxxxxxx` CONVERT | `{k, ~k}` with `k = {CHIP[0], m, c[5:0]}` |
| `11rrrrrr ...` READ 40..44 | `0049 004E 0054 0041 004E` |
| READ 59 | A `0035`, B `003A` |
| READ 60 | `CHIP + 1` |
| READ 61, 62, 63 | `0001`, `0040`, `0004` |
| READ of anything else | `0000` |
| `10rrrrrr dddddddd` WRITE | `{FF, d}`; nothing is stored |
| `01...` | `0000` |

The CONVERT data has last bits of both values, on both modules.

**Rules checked** (ns, `rhd2164.md` table, p. 11). A breach sets its bit.
A breached transfer is still played out, except a wrong edge count, which is
dropped without entering the pipeline.

| Bit | Rule | Limit |
|---|---|---|
| 0 | tCS1: CS fall to first SCLK rise | >= 20.8 |
| 1 | tCS2: last SCLK fall to CS rise | >= 20.8 |
| 2 | tCSOFF: CS high time | >= 154 |
| 3 | tCYCLE: CS fall to CS fall | >= 950 |
| 4 | tSCLK: rise to rise within a transfer | >= 41.6 |
| 5 | tSCLKH: high time | >= 20.8 |
| 6 | tSCLKL: low time between clocks | >= 20.8 |
| 7 | tMOSI: last MOSI change to SCLK rise | >= 10.4 |
| 8 | frame: not 16 rises, SCLK high at CS rise, an SCLK rise with CS high, or MOSI unknown at a rise | - |

Skip a check whose earlier edge has not happened yet (first transfer after time
zero) and do not treat the x-to-1 change of `cs_n` at reset as the end of a
transfer.

The header must say plainly: written from the same reading of the datasheet as
the design, so it proves the logic, not the reading.

## 4. Corner cases

1. `CS_HOLD` = 1 gives today's waveform on every clock, for every `SPI_DIV`.
2. CS high after a sweep's or list's last command is at least 18 ticks: the four
   emits finish before a new start is accepted.
3. `SPI_DIV` 0 with `CS_HOLD` 2 still breaks tCYCLE (875 ns). `CS_HOLD` does not
   make `SPI_DIV` 0 legal; the floor does.
4. `W 04 80000000` stores 15, not the minimum: the compare is unsigned.
5. `SPI_DIV_MIN` = 1: writing 0 answers `ok` and reads back 1.
6. `R 3f` and `R 80` never strobe the bus; `R 40` and `R 7f` do. Neither does
   `R c1`, whose low bits look like `41`.
7. `W 41 12` (malformed) answers `err` with no strobe.
8. `ext_ack` high at the wrong clock (E1, E3, or idle) has no effect.
9. `ext_ack` floating with `EXT_EN` = 0 changes nothing.
10. A read with `ext_ack` = 0 answers `err` whatever `ext_rdata` holds.
11. An own register read straight after an extension read returns its own value.
12. Reset during `T_EXT_W` or `T_EXT_A` returns to idle with both strobes low.
13. With one tick of hold at `SPI_DIV` 0 the last bit never appears at all:
    CS rises after 10.4 ns, before the 12 ns output delay.

## 5. Testbench plan

Both benches: `` `timescale 1ns/1ps ``, `default_nettype none`, a `chk` task that
counts checks and errors, and an `EXPECTED_CHECKS` constant. At the end print
`ALL CHECKS PASSED` and `$finish` only if `errors == 0` **and**
`checks == EXPECTED_CHECKS`; otherwise print the counts and `$fatal(1)`. A
watchdog calls `$fatal(1)` at 60 ms simulated time. Compare data with
`===`/`!==`, so an `x` always counts as wrong.

### 5.1 `tb_rev1_spi_hold`

**Set-up.** 96 MHz clock (`#5.2083` half period). A helper module in the same
file, `hold_rig #(CS_HOLD)`, holds one `spi_master`, two `rhd_stop_model`s
(`CHIP` 0 on `miso0`, 1 on `miso1`), a 14-entry command list, result
registers, and bus counters. Two rigs, `CS_HOLD` 1 and 2, share all stimulus.

Between master and models, in each direction:

- optional pad flip-flops (`pads` = 1): one 96 MHz register on `cs_n`, `sclk`,
  `mosi` out and on each MISO in, as `DESIGN.md` section 6 will have;
- a cable delay `line` in ns, as a transport delay
  (`always @(a) b <= #(line) a;`), applied once out and once back.

**List** (index: command): 0-4 READ 40..44, 5-9 READ 59..63, 10 CONVERT(5),
11 CONVERT(10), 12-13 READ 63. Entry i holds the result of command i-2, so
entries 2..13 are checked on module A and module B separately, both chips.
A phase passes for a module when all its words are right on both chips. The
expected words are written out in the bench, not taken from the model.

**Scan.** For each configuration: change settings while idle, pulse `clr`, run
the list at phases 0..15, and form a 16-bit mask (bit p = phase p passes).

| Cfg | `SPI_DIV` | line ns | pads | A, both holds | B, hold 1 | B, hold 2 | breach, hold 1 | breach, hold 2 |
|---|---|---|---|---|---|---|---|---|
| 1 | 1 | 3 | 0 | `0006` | `0002` | `0006` | `000` | `000` |
| 2 | 3 | 3 | 0 | `0006` | `0002` | `0006` | `000` | `000` |
| 3 | 1 | 3 | 1 | `000C` | `0004` | `000C` | `000` | `000` |
| 4 | 3 | 3 | 1 | `0006` | `0002` | `0006` | `000` | `000` |
| 5 | 1 | 5 | 0 | `0004` | `0000` | `0004` | `000` | `000` |
| 6 | 3 | 5 | 1 | `0004` | `0000` | `0004` | `000` | `000` |
| 7 | 0 | 3 | 0 | `0004` | `0000` | `0004` | `00A` | `008` |

All values **(measured)**. Breach is the OR of the two chips' masks.

Configurations 1 to 4 are the "done when" of `PLAN.md`: two phases with hold 2,
one with hold 1. Configurations 5 and 6 use a slightly longer cable: with a
worst-case chip, hold 1 leaves module B **no** phase, and hold 2 leaves it the
same one as module A. Configuration 7 shows the model does report a breach, and
that hold 2 cures tCS2 but not tCYCLE.

**Checks per configuration** (8 each, 56 in all): `A mask, hold 1`;
`A mask, hold 2`; `B mask, hold 1`; `B mask, hold 2`; `breach, hold 1`;
`breach, hold 2`; `every command taken, hold 1`; `every command taken, hold 2`
(`n_cmd` = 16 lists x 14 = 224 on each chip).

**Bus timing** (configurations 1 and 2, each rig). Count clocks at the master's
pins, minimum and maximum over the scan. Ignore CS high times that span the gap
between two lists.

| Check | Hold 1 | Hold 2 | × (`SPI_DIV`+1) clocks |
|---|---|---|---|
| `CS low` | 65 | 66 | min = max |
| `CS hold` (last SCLK fall to CS rise) | 1 | 2 | min = max |
| `CS high` | 19 | 18 | min = max |
| `command length` (CS fall to CS fall) | 84 | 84 | min = max |

That is 4 checks x 2 rigs x 2 dividers = 16. For `SPI_DIV` 1 the hold 2 rig
reads 132, 4, 36, 168 clocks; for 3 it reads 264, 8, 72, 336 **(measured)**.

**Datasheet limits** (3 checks x 2 rigs x 2 dividers = 12). Convert the measured
minimum clocks to ns with 1000/96 and compare: `tCS2 >= 20.8`,
`tCSOFF >= 154`, `tCYCLE >= 950`. Print each value next to its limit:

| | hold 1, div 1 | hold 2, div 1 | hold 1, div 3 | hold 2, div 3 |
|---|---|---|---|---|
| tCS2 | 20.83 | 41.67 | 41.67 | 83.33 |
| tCSOFF | 395.8 | 375.0 | 791.7 | 750.0 |
| tCYCLE | 1750 | 1750 | 3500 | 3500 |

**Sweeps** (`SPI_DIV` 1, line 3, no pads). One sweep at phase 1 and one at
phase 2. Clear the captured channels to `x` first. Expected value of channel n:
`{k, ~k}`, `k = {n >= 64, (n/32) odd, n % 32}` (last field six bits).

| Check | Phase 1 | Phase 2 |
|---|---|---|
| `sweep hold 1, module A wrong` | 0 | 0 |
| `sweep hold 1, module B wrong` | 0 | 64 |
| `sweep hold 2, module A wrong` | 0 | 0 |
| `sweep hold 2, module B wrong` | 0 | 0 |
| `sweep hold 2, link words` | `003A0035003A0035` | same |

10 checks, all **(measured)**.

**Model self-test** (9 checks + 1). A third `rhd_stop_model`, driven directly by
a task with these arguments in ns: CS fall to first rise, SCLK high, SCLK low,
MOSI set-up, last fall to CS rise, CS high, number of clocks. MOSI toggles at
CS fall and then `set-up` before each later rise. For each row: wait 2 us, pulse
`clr`, run two transfers, compare the whole mask.

| Row | cs1 | high | low | set-up | cs2 | off | clocks | mask |
|---|---|---|---|---|---|---|---|---|
| good | 40 | 40 | 40 | 40 | 40 | 300 | 16 | `000` |
| tCS1 | 15 | 40 | 40 | 40 | 40 | 300 | 16 | `001` |
| tCS2 | 40 | 40 | 40 | 40 | 15 | 300 | 16 | `002` |
| tCSOFF | 40 | 40 | 40 | 40 | 40 | 100 | 16 | `004` |
| tCYCLE | 21 | 21 | 21 | 21 | 21 | 160 | 16 | `008` |
| tSCLK + low | 40 | 21 | 15 | 15 | 40 | 600 | 16 | `050` |
| high | 40 | 15 | 30 | 30 | 40 | 600 | 16 | `020` |
| set-up | 40 | 40 | 40 | 5 | 40 | 300 | 16 | `080` |
| 15 clocks | 40 | 40 | 40 | 40 | 40 | 300 | 15 | `100` |

All **(measured)**. The clock period cannot be too short on its own, since both
halves meeting their limits already makes 41.6 ns, so bits 4 and 6 come together.
The extra check, `MISO unknown after CS rises`: during the good row, sample
MISO just before a CS rise (must be 0 or 1) and 1 ps after it (must be `x`).

`EXPECTED_CHECKS` = 56 + 16 + 12 + 10 + 10 = **104**.

**Manifest** `fpga/sim/rev1/tb_rev1_spi_hold.f`:

```
# CS_HOLD against a chip that stops driving when chip select rises (H1)
tb_rev1_spi_hold
fpga/sim/tb_rev1_spi_hold.sv
fpga/sim/models/rhd_stop_model.sv
fpga/rtl/rx/spi_master.sv
fpga/rtl/rx/miso_phase_select.sv
```

### 5.2 `tb_rev1_ctrl_ext`

**Set-up.** 40 MHz clock and 5 Mbaud, as `tb_ctrl_regs.sv` does to keep the run
short. Bit-bang whole lines on the serial wires and compare whole replies; send
and receive in parallel, because the reply can start before the last stop bit
ends (copy that bench's method, not its file). Four units, each with its own
`rx` and `tx`:

| Unit | What | Parameters |
|---|---|---|
| X | `uart_rx` + `ctrl_regs` + `uart_tx` + responder | `EXT_EN` 1, `ID_VALUE` `1C100003`, `SPI_DIV_RESET` 3, `SPI_DIV_MIN` 1 |
| D | the same, all defaults | default |
| T | `rx_top`, `CLK_HZ` 40000000, `BAUD` 5000000 | `CS_HOLD` 2, `ID_VALUE` `1C100003`, `SPI_DIV_RESET` 3, `SPI_DIV_MIN` 1 |
| U | `rx_top`, same clock and baud | default |

T and U have `miso0`, `miso1` and `esp_ready` tied to 0.

**Responder** (X and D). 64 words, cleared at start. `40`-`4F` and `7F` exist;
`4F` is read-only; the rest do not exist. It registers its answer one clock
after the strobe, and on **every other clock** it drives the wrong thing:
`ext_ack` inverted from what the current address deserves, and
`ext_rdata` = `BAD0BAD0`. A sample taken a clock early or late then fails.

It counts `n_wr`, `n_rd` and `n_bad`, where `n_bad` steps for: both strobes at
once, a strobe longer than one clock, an address outside `40`-`7F` with a
strobe, or `ext_addr` outside `40`-`7F` at any time after reset.

**Checks, unit X** (in order; each line is one check on the reply):

| # | Send | Reply | |
|---|---|---|---|
| 1 | `R 1f` | `1f=1c100003` | ID_VALUE |
| 2 | `R 04` | `04=00000003` | SPI_DIV_RESET |
| 3 | `W 04 00000000` | `ok` | |
| 4 | `R 04` | `04=00000001` | raised to the minimum |
| 5 | `W 04 00000001` | `ok` | |
| 6 | `R 04` | `04=00000001` | the minimum itself |
| 7 | `W 04 00000002` | `ok` | |
| 8 | `R 04` | `04=00000002` | above the minimum: untouched |
| 9 | `W 04 80000000` | `ok` | |
| 10 | `R 04` | `04=0000000f` | unsigned, saturates high |
| 11 | - | `n_wr` = `n_rd` = 0 | own registers never use the bus |
| 12 | `W 40 cafe1234` | `ok` | lowest address |
| 13 | `R 40` | `40=cafe1234` | |
| 14 | `W 7F 0badf00d` | `ok` | highest address, upper case |
| 15 | `R 7f` | `7f=0badf00d` | |
| 16 | `R 40` | `40=cafe1234` | the two are separate |
| 17 | `R 1f` | `1f=1c100003` | own register after an extension read |
| 18 | - | `n_wr` = 2, `n_rd` = 3 | one strobe per line |
| 19 | `R 50` | `err` | no such address |
| 20 | `W 50 00000001` | `err` | |
| 21 | `W 4f 00000001` | `err` | read-only: responder refuses |
| 22 | `R 4f` | `4f=00000000` | and nothing was stored |
| 23 | - | `n_wr` = 4, `n_rd` = 5 | refused lines did strobe |
| 24 | `R 3f` | `err` | |
| 25 | `R 80` | `err` | |
| 26 | `R c1` | `err` | |
| 27 | `W 80 00000001` | `err` | |
| 28 | `W 41 12` | `err` | malformed |
| 29 | `R 4g` | `err` | malformed |
| 30 | - | counts still 4 and 5 | none of 24 to 29 strobed |
| 31 | - | `n_bad` = 0 | |
| 32 | `R 01` | `01=0000bb80` | still alive |

Then reset during a transaction, twice: send `R 40`, wait for the strobe, and
raise `rst` so it is sampled at E1 (first time) or E2 (second time). Hold it 4
clocks. Checks 33 and 34: both strobes are 0 after reset and no reply starts
within 20 bit times. Checks 35 and 36: `R 1f` answers after each reset.
Check 37: `R 04` answers `04=00000003` again.

**Checks, unit D:** `R 1f` = `1f=1c100002`; `R 04` = `04=00000000`;
`W 04 00000005` = `ok`; `W 04 00000000` = `ok`; `R 04` = `04=00000000`;
`R 40`, `W 40 00000001`, `R 7f`, `W 7f 00000001` each `err`;
`n_wr` = `n_rd` = 0. That is 10. The responder is connected here on purpose: its
idle `ext_ack` is often 1 and must be ignored.

**Checks, units T and U** (the parameters really reach the inner modules):

| Check | T | U |
|---|---|---|
| `R 1f` | `1f=1c100003` | `1f=1c100002` |
| `R 04` | `04=00000003` | `04=00000000` |
| `W 04 00000000` | `ok` | `ok` |
| `R 04` | `04=00000001` | `04=00000000` |
| `R 40` | `err` | `err` |
| `W 40 00000001` | `err` | `err` |
| `W 22 00000003` | `ok` | `ok` |
| `W 23 00000001` (plays 3 commands) | `ok` | `ok` |
| CS low, clocks, all 3 | 132 | 65 |
| last SCLK fall to CS rise, clocks | 4 | 1 |
| CS high between them, clocks | 36 | 19 |

11 each, 22 in all. Unit T **(measured)**. Start the bus counters after reset, since
`cs_n` moves from x at time zero, and wait 30 us before reading them.

`EXPECTED_CHECKS` = 37 + 10 + 22 = **69**.

**Manifest** `fpga/sim/rev1/tb_rev1_ctrl_ext.f`:

```
# ctrl_regs extension bus, ID and SPI_DIV parameters, and rx_top passing them on
tb_rev1_ctrl_ext
fpga/sim/tb_rev1_ctrl_ext.sv
fpga/rtl/rx/rx_top.sv
fpga/rtl/rx/ctrl_regs.sv
fpga/rtl/rx/uart_rx.sv
fpga/rtl/rx/uart_tx.sv
fpga/rtl/rx/spi_master.sv
fpga/rtl/rx/miso_phase_select.sv
fpga/rtl/rx/diag_mem.sv
fpga/rtl/rx/frame_builder.sv
fpga/rtl/rx/dgram_mem.sv
fpga/rtl/rx/slot_fifo.sv
fpga/rtl/rx/qspi_master.sv
fpga/rtl/gen/pattern_gen.sv
```

No Python step in either manifest.

### 5.3 What to run

```
./fpga/sim/run_rev1_sim.sh tb_rev1_spi_hold tb_rev1_ctrl_ext
REV1_SKIP=1 ./fpga/sim/run_sim.sh      # must end "SUMMARY: 8/8 testbenches passed."
python3 tools/gen_contract.py --check
```

`git status` must show no change to any existing testbench.

## 6. Mutation list

Break a scratch copy, never the repository file, and run the bench against it.
Report which check failed for each.

| # | Break | Must fail |
|---|---|---|
| 1 | `CS_HIGH_TICK = SCLK_TICKS + 1` (ignore `CS_HOLD`) | hold: `B mask, hold 2`, `CS hold` |
| 2 | default `CS_HOLD` = 2 in `spi_master` | existing `tb_spi_master`: "CS low for 65 ticks" |
| 3 | lengthen `TAIL` to 21 with hold 2 and move the emits to match | hold: `command length` |
| 4 | capture stops at tick 65 (`T_CAP_HI` = 65) | hold: `B mask, hold 2` |
| 5 | model keeps driving after CS rises (drop the `cs_n` term) | hold: `B mask, hold 1`, `MISO unknown after CS rises` |
| 6 | model does not check tCS2 | hold: configuration 7 breach, self-test tCS2 |
| 7 | sample `ext_ack`/`ext_rdata` at E1 (skip `T_EXT_W`) | ctrl: 12, 13 |
| 8 | sample them at E3 (one extra wait) | ctrl: 12, 13 |
| 9 | decode the bus as `addr_q[6]` only | ctrl: 26, 30 |
| 10 | ignore `ext_ack` (always 1) | ctrl: 19 to 21 |
| 11 | bus decode ignores `EXT_EN` | ctrl: unit D strobe count |
| 12 | strobe before checking the line is well formed | ctrl: 30 |
| 13 | drop the `SPI_DIV_MIN` compare | ctrl: 4, unit T |
| 14 | make the minimum compare signed | ctrl: 10 |
| 15 | `rx_top` does not pass `CS_HOLD` (then `ID_VALUE`, `SPI_DIV_RESET`, `SPI_DIV_MIN`) | ctrl: unit T |

For 14, write the low compare first in the mutated copy; behind the
saturate-high compare a signed low compare may never be reached.

## 7. Calls made

1. **"Sampled on the clock after the strobe" means edge E2** in 3.2: the
   responder registers its answer at the edge where it sees the strobe, and
   `ctrl_regs` samples at the next edge. A combinational answer does not work.
2. **`ext_ack` means "this access is accepted"**, not only "the address
   exists": the responder refuses writes to read-only addresses itself.
   Otherwise they would answer `ok`, unlike every other read-only register.
3. **`ext_addr` resets to `40` and holds between strobes**, so "always in
   40..7F" is literally true.
4. **The model gives MISO as `x` from each edge until `T_MISO`**, and defaults to
   the 12 ns maximum. The datasheet gives no hold time, so this is the worst chip
   it allows. "Two phases against one" then depends on cable delay. The bench
   uses 3 ns each way for that result and adds longer cases, where hold 1 has no
   phase at all.
5. **The two-against-one result is shown at `SPI_DIV` 1 and 3 only.** At 0 a
   worst-case chip leaves one phase at best, and 0 is not legal anyway.
6. **The model covers the timing rules too**, since `DESIGN.md` section 10 says
   models must complain about breaches. The self-test proves each report works.
7. **`rx_top` is tested with non-default parameters** in `tb_rev1_ctrl_ext`.
   Nothing else would notice a parameter that was not passed down.
8. **Elaboration checks** on `CS_HOLD` (1 to 5) and on
   `SPI_DIV_MIN <= SPI_DIV_RESET <= 15` were added; `DESIGN.md` does not ask.
9. **`ctrl_regs` keeps its active-high `rst`.** Section 10 asks for active-low,
   but the port exists and `rx_top` and the old bench use it.
10. **Rev1's `SPI_DIV` reset value is 3**, from `DESIGN.md` section 9.
    `rhd2164.md` recommends 1. Only the parameter is built here; the value is set
    where Rev1 instantiates the module.

**Points in `DESIGN.md` to correct** (not edited here):

- Section 7 names the extension bus but gives no signals or timing. `rev1_regs`
  needs the table in 3.2, including the registered answer and the refusal of
  writes to read-only addresses.
- Section 9, `rx_top.sv` row: says only "tie off the extension bus". The file
  also gains four parameters.
- Section 9: hold 2 gives module B the same window as module A. It does not
  promise two phases. With a worst-case chip and 5 ns each way, both modules have
  one phase at `SPI_DIV` 1.
- Section 9: one tick at `SPI_DIV` 1 is 20.83 ns, not "exactly" 20.8. It passes
  by 0.03 ns, which pin skew can use up.
- Section 5.1: the shortest sample period at `SPI_DIV` 1 is 5,882 clocks by the
  formula in `CONTRACTS.md` section 4, not 5,880.
- Section 2 module list: "Two parameters added" is out of date. `spi_master`
  gains one, `ctrl_regs` four and a bus, `rx_top` four.
- Sections 7 and 9 do not say that the present host bring-up tool stops on Rev1:
  it requires ID `1C100002` and Rev1 reads `1C100003`. Its default `SPI_DIV` of 0
  would also fail read-back. Section 8 should list both for the host side.
