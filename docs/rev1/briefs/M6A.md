# M6A brief: messages from the ESP (`backchan_rx`)

## 1. Purpose

`backchan_rx` listens to one UART line from the ESP and turns checked message
frames into strobes for `stream_ctrl` (M6B): acknowledge, resend range,
wall-clock time, link state. Nothing leaves the module before the frame's CRC
has been checked, and a damaged frame never costs the good frame after it.

Sources: `DESIGN.md` 5.7, 6, 8 and 10; `datasheets/esp32c5.md`. Where this
brief is more exact than `DESIGN.md`, follow the brief; section 7 lists each
such place. The scheme below was tried in a throwaway prototype; numbers called
"measured" come from it.

## 2. Files

| File | What |
|---|---|
| `fpga/rtl/rev1/backchan_rx.sv` | `backchan_rx` and its helper `backchan_uart` |
| `fpga/sim/tb_rev1_backchan.sv` | the testbench, with its helper `backchan_rig` |
| `fpga/sim/rev1/tb_rev1_backchan.f` | manifest |
| `tools/rev1/backchan.py` | frame builder, parser and self-test (standard library) |

All four are new. No existing file changes. `fpga/rtl/rx/uart_rx.sv` is **not**
used: it drops a byte with a bad stop bit without saying so. The error could
not be counted, and the frame would be one byte short.

## 3. Modules

### 3.1 The frame

| Byte | Field |
|---|---|
| 0 | `C3` |
| 1 | type |
| 2 | length N, 0 to 16 |
| 3 to 2+N | payload, multi-byte fields little-endian |
| 3+N | CRC, low byte |
| 4+N | CRC, high byte |

The CRC covers bytes 1 to 2+N. CRC-16/CCITT-FALSE: polynomial `1021`, start
`FFFF`, most significant bit first, no reflection, no final XOR; `123456789`
gives `29B1`. The longest frame is 21 bytes.

| Type | N | Payload |
|---|---|---|
| `01` ACK | 4 | `off` u32 |
| `02` RANGE | 8 | `from` u32, `to` u32 |
| `03` TIME | 6 | `unix_s` u32, `ms` u16 |
| `04` LINK | 1 | `state` u8 |
| any other | 0 to 16 | unknown: CRC checked, counted, skipped |

Reference frames. The bench and the Python both hold these as constants:

```
ACK   off 12345678                    C3 01 04 78 56 34 12 4C 12
ACK   off C3C3C3C3                    C3 01 04 C3 C3 C3 C3 41 3F
RANGE from 89ABCDEF to 01234567       C3 02 08 EF CD AB 89 67 45 23 01 B8 36
TIME  unix_s 6A4F1C80 ms 999          C3 03 06 80 1C 4F 6A E7 03 A1 5C
LINK  0                               C3 04 01 00 6D 23
LINK  1                               C3 04 01 01 4C 33
type 7F, N = 0                        C3 7F 00 68 05
type 05, N = 16, payload 00 .. 0F     C3 05 10 00 01 02 03 04 05 06 07 08 09 0A 0B 0C 0D 0E 0F 01 0A
```

### 3.2 `backchan_rx`: ports

```systemverilog
module backchan_rx #(
    parameter int CLK_HZ   = 96_000_000,
    parameter int BAUD     = 115_200,
    parameter int GAP_CLKS = CLK_HZ / 50     // 20 ms: longest idle time inside a frame
) (
    input  wire        clk,            // 96 MHz
    input  wire        rst_n,          // synchronous, active low
    input  wire        enable,         // level: 0 = ignore the line, forget any part frame
    input  wire        clear,          // strobe: zero the four counters
    input  wire        rx,             // asynchronous, idle high (sdio_d[1], after its pad flop)
    input  wire [31:0] tick,           // free-running 96 MHz time base

    output reg         ack_stb,        // one clock: ACK received
    output reg  [31:0] ack_off,        // everything below this offset has reached the PC
    output reg         range_stb,      // one clock: RANGE received
    output reg  [31:0] range_from,     // first offset to send again
    output reg  [31:0] range_to,       // end of the range (not included)
    output reg         time_stb,       // one clock: TIME received
    output reg  [31:0] time_unix_s,    // seconds
    output reg  [15:0] time_ms,        // milliseconds, as sent, not range-checked
    output reg  [31:0] time_tick,      // tick at which the frame's first byte arrived (3.5)
    output reg         link_stb,       // one clock: LINK received
    output reg  [7:0]  link_state,     // 0 = down, 1 = up, as sent, not range-checked

    output reg  [31:0] msgs_good,      // accepted frames of types 01 to 04
    output reg  [31:0] msgs_unknown,   // frames of another type with a good CRC
    output reg  [31:0] err_crc,        // whole frame, wrong CRC
    output reg  [31:0] err_frame       // bad stop bit, stray byte, wrong length, gap
);
```

- Every output resets to 0. A type's fields load at the same clock edge that
  raises its strobe, and hold until the next message of that type, through
  `enable` = 0 as well.
- Counters wrap. `clear` zeroes all four and nothing else, and wins over an
  increment in the same clock. It works with `enable` = 0 too.
- `enable` = 0 holds the receiver, buffer pointers, gap counter and parser in
  their reset state: no strobes, no counts.
- There is no ready: `stream_ctrl` must take each strobe. Two strobes are
  normally at least one LINK frame (6 characters) apart, but after a rescan
  (3.4) they can be about 12 clocks apart. No two are ever in one clock.
- Under `synthesis translate_off`: `$fatal` if `CLK_HZ / BAUD` < 32 or
  `GAP_CLKS` < one character (10 bits), and if the buffer ever overflows (3.4).

Nothing connects to this module yet. For M7: `rx` is `sdio_d[1]` from the top's
input pad flop, which adds one clock; `tick` is the same counter that feeds
`emg_stage`; `enable`, `clear` and the counters go to `rev1_regs`. For M6B:
`time_tick` becomes `t_cap` of the TIME record.

### 3.3 `backchan_uart` (helper, same file)

```systemverilog
module backchan_uart #(
    parameter int DIV = 833            // clocks per bit, CLK_HZ / BAUD
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       enable,          // 0: hold in reset (not the synchroniser)
    input  wire       rx,              // asynchronous
    output reg  [7:0] data,            // the byte, with valid (reset 0)
    output reg        valid,           // one clock: a byte with a good stop bit
    output reg        bad,             // one clock: a byte whose stop bit was low
    output wire       idle             // 1 in R_HIGH and R_IDLE
);
```

Two-flop synchroniser marked `(* ASYNC_REG = "TRUE" *)`, reset to 1, not
affected by `enable`. `HALF = DIV / 2`; the counter is `$clog2(DIV)` bits.

| State | Does |
|---|---|
| `R_HIGH` (reset state) | wait for the line to be high, then `R_IDLE` |
| `R_IDLE` | counter 0; line low: `R_START` |
| `R_START` | when the counter is `HALF` - 1, look again and zero it: low gives `R_DATA`, high gives `R_IDLE` (a glitch: no byte, no error) |
| `R_DATA` | sample when the counter is `DIV` - 1 and zero it; 8 bits, low bit first |
| `R_STOP` | sample when the counter is `DIV` - 1. High: pulse `valid`, go to `R_IDLE`. Low: pulse `bad`, go to `R_HIGH` |

`R_HIGH` is what makes a line stuck low count once rather than once per
character. The bit timer restarts at every start bit, as in `uart_rx`. Going
to `R_IDLE` in the middle of the stop bit leaves half a bit for a fast sender.

### 3.4 Buffer, parser and counting

**Why there is a buffer.** A damaged frame can contain `C3`, and a false start
found there can claim bytes of the next, good frame. So the parser never
throws away a byte until it knows it does not start a good frame: when a try
fails, it goes back to the byte **after that try's `C3`** and reads again.

**Buffer.** 32 entries of 42 bits, `{kind[1:0], tick[31:0], data[7:0]}`:

| Kind | Written when | Meaning |
|---|---|---|
| 0 BYTE | `valid` | a good byte |
| 1 BAD | `bad` | a byte with a bad stop bit |
| 2 GAP | the gap counter ends | the line has been idle for `GAP_CLKS` |

One write port, one registered read port, no reset on array or read register:

```systemverilog
always @(posedge clk) begin
    if (we) mem[wp] <= {kind, tick, data};
    q <= mem[rp];
end
```

This is the `dgram_mem.sv` form. At 32 deep Vivado will probably choose LUT
memory, which is right for this size: do not force a block RAM.

Three 5-bit pointers, all reset to 0: `wp` (write), `sp` (start of the current
try), `rp` (next entry to read). A try is at most 21 entries and a rescan takes
under 200 clocks, less than one character even at `DIV` = 32, so the buffer
cannot fill (measured maximum: 21). There is no overflow logic, only the
simulation `$fatal` when a write would make `wp + 1 == sp` (5-bit sum).

**Gap counter**, `$clog2(GAP_CLKS + 1)` bits. `valid` or `bad` zeroes it and
clears `gap_sent`. Otherwise it counts while `idle` is 1 and `gap_sent` is 0.
At `GAP_CLKS` it writes one GAP entry and sets `gap_sent`. So there is exactly
one GAP entry per idle period, also after reset, and also when no frame is
open. If it falls in the same clock as `valid` or `bad`, the byte wins.

**Parser.** Two states, two clocks per entry:

- `P_WAIT`: `rp` is on the memory address. If `rp != wp`, go to `P_USE`.
- `P_USE`: `q` holds the entry. Act on it, go to `P_WAIT`.

`idx[4:0]` counts the entries taken in this try. In `P_USE`:

| `idx` | Entry | Action |
|---|---|---|
| 0 | GAP | skip: `sp`, `rp` + 1, `quiet` = 0. Not an error |
| 0 | BYTE `C3` | keep its tick, CRC = `FFFF`, `idx` = 1, `rp` + 1 |
| 0 | anything else | **fail**, frame |
| over 0 | BAD or GAP | **fail**, frame |
| 1 | type | store, step CRC |
| 2 | length | over 16, or known type and not its N: **fail**, frame. Else store, step CRC |
| 3 to 2+N | payload | step CRC, `pl <= {data, pl[63:8]}` |
| 3+N | CRC low | store |
| 4+N | CRC high | compare all 16 bits. Wrong: **fail**, CRC. Right: **accept** |

Compare the length on all 8 bits. `idx` sums need 5 bits (4 + 16 = 20). `pl`
is 64 bits. After the payload: `off` = `pl[63:32]`; `from` = `pl[31:0]`, `to` =
`pl[63:32]`; `unix_s` = `pl[47:16]`, `ms` = `pl[63:48]`; `state` = `pl[63:56]`.
Unknown types shift through `pl` and are dropped. The CRC step is a function
with a constant-bound loop of 8, as in `crc32_byte.sv`.

- **accept**: `sp`, `rp` = `rp` + 1, `idx` = 0, `quiet` = 0. Known type: load
  its fields, pulse its strobe, `msgs_good` + 1. Unknown: `msgs_unknown` + 1.
- **fail**: `sp`, `rp` = `sp` + 1, `idx` = 0, and the counting rule below.

**Counting rule.** One damaged frame makes many failed tries (each left-over
byte is one), and must count once. `quiet[4:0]` is the number of further
start positions whose failure is not counted. On **fail**:

- `quiet` is not 0: count nothing, `quiet` - 1.
- `quiet` is 0: add 1 to `err_crc` or `err_frame`, and set `quiet` to
  - 4 + N for a CRC failure of a known type: the rest of that frame, whose
    length has been checked;
  - 20 otherwise: the rest of the longest frame, as the real length is unknown.

A good frame (known or unknown type) or a GAP at `idx` 0 sets `quiet` to 0. The
result: a damaged frame with a good frame or a 20 ms pause after it counts
exactly once. Several damaged frames in a row can count as fewer. A frame split
by a gap counts twice, once for each piece, because the GAP ends the first event.

### 3.5 Timing

Clock 0 is the one in which `R_STOP` samples a good stop bit (parser idle):

| Clock | What |
|---|---|
| 0 | stop bit sampled |
| 1 | `valid` high; the entry is written with the value `tick` has now; `wp` steps at the end |
| 2 | `P_WAIT` sees `rp != wp`; the memory is read |
| 3 | `P_USE` |
| 4 | after the last byte of a good frame: strobe high for this clock only, new fields visible, counter already stepped. Error counters step here too |

"The first byte arrived" means clock 1 of the `C3` byte. If the line falls in
clock E (captured by the first synchroniser flop at the end of E), clock 1 is
**E + 3 + HALF + 9 x DIV**: E + 7,916 at the default rate (82.5 us). The strobe
is three clocks later: E + 7,919 for a last byte whose start edge is at E.

`time_tick` comes from the entry's stored tick, never from `tick` at the time
of parsing: after a damaged frame, a good frame can be parsed up to 20 ms late.

## 4. Corner cases

1. `C3` inside a good frame's payload: no effect, the frame is taken whole.
2. A truncated frame directly followed by a good one: the first try takes
   bytes of the good frame, fails, and the rescan finds the good frame.
3. A damaged frame ending in something like `C3 05 10`: the false start wants
   more bytes than come. If the line goes quiet, the good frame behind it is
   delivered when the GAP entry arrives, 20 ms late, with the right tick.
4. Several entries can be parsed in one go; two good frames may then give
   strobes close together, in order.
5. A bad stop bit on a line with no pause: the receiver may look for its next
   start bit in the middle of a character, and cannot know. The next frame is
   safe if the line is idle for one character first.
6. Line stuck low for any time: one BAD entry, so one `err_frame`, no strobe.
7. Low pulses shorter than half a bit: ignored and not counted.
8. Line low when reset or `enable` lets go: one `err_frame` at most.
9. Length 0 (unknown type): the CRC follows the length directly.
10. Length 16 is legal for an unknown type, 17 is refused at byte 2.
11. The gap is measured as idle line, so the time a character takes does not
    count, and half a stop bit does.
12. `tick` wraps: `time_tick` is just the stored value.
13. A complete valid frame embedded in a damaged frame's payload is accepted.
    Any resynchronising parser does this. Do not put one in a test payload.
14. A false start passes the CRC by chance once in 65,536. Accepted.
15. A TIME message with `ms` over 999, a RANGE with `from` over `to`, or a LINK
    state over 1 is delivered as sent. Judging it is `stream_ctrl`'s job.

## 5. Testbench: `tb_rev1_backchan`

### 5.1 Structure

`` `timescale 1ns/1ps ``. `parameter integer SEED = 1`. Plain tasks,
`$random(seed)`. `backchan_rig` holds one DUT, its clock (half period 5.208 ns,
gated by a `run` bit so an unused rig costs no time), a `tick` counter with a
settable start, the line, tasks and monitors. The top calls the rigs by
hierarchical name, one after the other.

| Rig | Parameters | Use |
|---|---|---|
| `fast` | `DIV` 32, `GAP_CLKS` 960 (three characters) | everything in the first table of 5.2 |
| `full` | all DUT defaults | true rate, baud error, 20 ms gap |

For `fast` use `CLK_HZ` 32000 and `BAUD` 1000. **Keep `full` short**: the
prototype ran at roughly 250,000 clocks a second, so one character at the
default rate costs about 0.03 s and a 20 ms gap about 8 s.

Rig tasks:

- `mk(type, len, payload[127:0])`: build a frame with the bench's **own**
  bit-serial CRC function (not copied from the RTL's loop).
- `send_byte(byte, stop)`: in `fast`, drive on the falling clock edge, `DIV`
  clocks per bit, and save `t_start = tick` when the start bit begins. In
  `full`, use real delays from a settable bit time (nominal 8680.6 ns).
- `send(n)`: the first n bytes of the frame, no pauses. `quiet_line`: idle
  for `GAP_CLKS` + 2 characters.
- `snap` and `expect_delta(...)`: remember, then compare the change of the
  strobe count and of each of the four counters.

The good frame sent after a damaged one overwrites the frame array: work out
the expected error kind before building it (the prototype bench got this wrong).

Monitors, always on in both rigs, starting at reset release:

| Check | Pass condition |
|---|---|
| `m_log` | (feeds the others) every clock with a strobe high logs type, fields and `tick`; a strobe two clocks long is therefore two events |
| `m_one` | never two strobes in one clock |
| `m_hold` | each type's fields differ from the clock before only in a clock where that type's strobe is high, or after reset |
| `m_known` | no output is ever x |

### 5.2 Checks

Rig `fast`. "Good frame" means a known one whose fields are checked too.
"Directly" means with no pause. Every row, and every case or round inside a
row, ends with `quiet_line` before the counts are compared, unless it says
otherwise.

| Check | Stimulus | Pass condition |
|---|---|---|
| `crc_check` | bench CRC of `123456789` | `29B1` |
| `golden` | the eight frames of 3.1, sent as constants | `mk` builds the same bytes; six good with the right fields, two unknown, no errors |
| `types` | each known type with 0s, all ones, `C3` in every payload byte, a counting pattern `01 02 03 ..`, and 8 random payloads; LINK also with state 0, 1, 2, `C3` | one strobe each, right fields, no error |
| `b2b` | 40 random frames of all known types and unknown ones, no pause between | every known one logged once, in order, right fields; counters match |
| `latency` | each known type, line quiet before | strobe at `t_start` of the last byte + 6 + `HALF` + 9 x `DIV` (exact) |
| `tick_plain` | TIME, with `tick` started so that it wraps inside the frame | `time_tick` = `t_start` of its `C3` + 3 + `HALF` + 9 x `DIV` (exact) |
| `tick_late` | bytes `C3 05 10`, then TIME directly | one TIME, after the gap, same exact formula |
| `corrupt` | for each known type and two unknown ones (N = 5 and 16), for 3 payloads (one with `C3 09 10` inside where it fits): every byte in turn XORed with a random non-zero value; then a good frame, once directly after and once after a quiet line | exactly one strobe (the good frame's); `err_crc` + `err_frame` rises by exactly 1, in the right counter: see below |
| `trunc` | the same frames cut after 1 to L-1 bytes, then a good frame, directly and after a quiet line | one strobe, one error in total |
| `len_bad` | each known type with every length 0 to 16 except the right one, CRC made to match | no strobe, one `err_frame` each |
| `len_now` | `C3 09 11`, then after a quiet line `C3 01 05` | each time `err_frame` has risen by 1 within 10 clocks of the third byte's stop sample, before any quiet line |
| `unknown` | types 00, 05, 7F, C3, FF with N = 0, 1, 15, 16, each directly followed by a good frame | `msgs_unknown` + 1, no error, good frame taken |
| `unk_short` | an unknown frame with N = 10 whose length byte is changed to 3, then a good frame directly | one strobe, exactly one error |
| `count_two` | two ACK frames with a damaged payload byte, directly one after the other | `err_crc` + 2 |
| `count_good` | wrong-length LINK, good LINK, wrong-length LINK, no pauses | `err_frame` + 2, one strobe |
| `count_gap` | one stray byte `55`, quiet line, one stray byte `55` | `err_frame` + 2 |
| `gap_ok`, `gap_bad` | ACK with extra idle time after its fifth byte: `GAP_CLKS` - `HALF` - 10 clocks, then `GAP_CLKS` + 10 | accepted, no error; no strobe, `err_frame` + 2 (each piece counts) |
| `stop_bad` | RANGE with a low stop bit on its fifth byte, 2 characters idle, good ACK | one strobe, one `err_frame`, no `err_crc` |
| `stuck_low` | line low for 50 characters, high for 2 bits, good ACK | one strobe, one `err_frame` in total |
| `glitch` | 20 low pulses of 1 to `HALF` - 4 clocks, one character apart | no strobe, no counter moves |
| `noise` | 300 rounds: 0 to 15 random bytes (a quarter of them `C3`, a quarter under 16), then a good ACK carrying the round number | exactly one strobe per round, right value |
| `noise_line` | 200 random line levels, each 1 to 3 x `DIV` clocks, then line high, `quiet_line`, a good frame | one strobe |
| `enable_off` | `enable` falls in mid-frame; a good frame while it is 0; back to 1 on a quiet line; a good frame | only the last gives a strobe; counters and fields hold while 0; no error |
| `clear` | `clear` with all four counters non-zero; then `clear` held through the end of a good frame | all 0; still 0, but the strobe came |
| `reset_mid` | `rst_n` low for 3 clocks in mid-frame, line high, good frame | all outputs 0 after reset; then one strobe |

If the chosen seed makes the noise contain a valid frame by chance (one in
65,536 per false start), change the seed and say so; do not loosen the check.

Error kind in `corrupt`, for byte j of the damaged frame:

- j = 0: frame.
- j = 1: frame if the new type is known and its N differs from the length
  sent, else CRC.
- j = 2: frame for a known type or a new length over 16. For an unknown type
  with a new length of 16 or less either kind is right: check the sum only.
- j over 2: CRC.

Rig `full`:

| Check | Stimulus | Pass condition |
|---|---|---|
| `f_baud` | at bit times of 1.00, 0.98 and 1.02 x nominal: three back-to-back frames (ACK `FF00AA55`, ACK `00FF0180`, TIME) | all good, no error. The prototype worked from -5 % to +5 % and failed at 6 % |
| `f_tick` | the TIME of the nominal run | `time_tick` is its start edge + 7,916, within 2 ticks |
| `f_gap_ok`, `f_gap_bad` | ACK with 19 ms, then 21 ms, of extra idle after its fifth byte | accepted; no strobe, `err_frame` + 2 |

Do not call `quiet_line` in `full`: wait a few characters instead.

### 5.3 End

`chk(cond, name)` counts checks and errors and prints failures. Compare the
number of checks run with an expected constant. Print `ALL CHECKS PASSED` and
`$finish` only when there are no errors and the count matches; else
`$fatal(1, ...)`. A watchdog in simulated time ends with `$fatal`. Compare
with `!==`, so that x fails.

### 5.4 Manifest `fpga/sim/rev1/tb_rev1_backchan.f`

```
# messages from the ESP: UART receiver and frame parser
tb_rev1_backchan
fpga/sim/tb_rev1_backchan.sv
fpga/rtl/rev1/backchan_rx.sv
timeout: 900
post: python3 tools/rev1/backchan.py selftest
```

The prototype's version of `corrupt`, `trunc` and `noise` took 36 s in all.

### 5.5 `tools/rev1/backchan.py`

Style as `tools/rev1/record.py`: `argparse`, `main(argv)` returning the exit
code. The docstring is the firmware author's reference: the frame table, the
CRC, and the sender's rules of section 7, item 12.

- `crc16(data, crc=0xFFFF)`, written out bit by bit.
- `frame(type, payload)`; `ValueError` if the payload is over 16 bytes or the
  type is not 0 to 255. `ack(off)`, `range_msg(start, end)`,
  `time_msg(unix_s, ms)`, `link(state)`.
- `class Parser`: `feed(data)`, `gap()`, `bad()`, each returning the list of
  known messages now complete, as `(type, payload)`; attributes `good`,
  `unknown`, `err_crc`, `err_frame`. Same rescan and counting rules as 3.4.
- Commands: `build ack|range|time|link VALUE...` prints the frame in hex;
  `parse HEX...` prints messages and counts, with a `gap()` at the end;
  `selftest`. Exit 0, 1 (a check failed or `parse` met an error), 2 (usage).

`selftest` prints a pass or FAIL line per case and exits 1 on any failure:

1. `crc16(b"123456789")` is `29B1`; for 200 seeded random strings of 0 to 40
   bytes it equals `binascii.crc_hqx(data, 0xFFFF)`, an independent version in
   the standard library.
2. The eight reference frames of 3.1, byte for byte, built and parsed.
3. Every single-byte change of each reference frame (all 255 other values of
   every byte), followed by a good ACK and `gap()`: only the ACK, one error.
4. Every truncation, followed by the ACK and `gap()`: only the ACK, one error.
5. `C3 05 10`, ACK: nothing until `gap()`, then the ACK.
6. The three `count_*` cases of 5.2 with the same totals.
7. `bad()` inside a frame: one `err_frame`, no message.
8. Oversized payload refused by `frame`.

## 6. Mutations

Break a scratch copy in each way; the named check must fail. Items 1 to 12 were
tried on the prototype and caught. Items 8 to 12 survived its first bench and
were caught only once the directed checks named here were added, so do not leave
those out. Items 13 to 17 have not been shown to be caught.

| # | Break | Must be caught by |
|---|---|---|
| 1 | on fail, continue at `rp` + 1 instead of `sp` + 1 | `trunc` |
| 2 | ignore `quiet` when counting | `corrupt` |
| 3 | no GAP entry | `trunc`, `gap_bad` |
| 4 | drop a BAD byte silently (what `uart_rx` does) | `stop_bad`, `stuck_low` |
| 5 | after a bad stop bit go to `R_IDLE`, not `R_HIGH` | `stuck_low` |
| 6 | compare only the low CRC byte | `corrupt` |
| 7 | no length check for known types; separately, no limit of 16 | `len_bad`; `len_now` |
| 8 | `quiet` always 20 | `count_two` |
| 9 | `quiet` = 4 + N also for unknown types | `unk_short` |
| 10 | a good frame does not zero `quiet` | `count_good` |
| 11 | a GAP does not zero `quiet` | `count_gap` |
| 12 | `time_tick` from `tick` when parsed | `tick_plain`, `tick_late` |
| 13 | swap `from` and `to`, or two bytes of any field | `golden`, `types` |
| 14 | load fields as payload arrives, before the CRC | `m_hold` |
| 15 | sample at the edge of the bit (no `HALF`) | `latency`, `f_baud` |
| 16 | `GAP_CLKS` default 10 times too small or too large | `f_gap_ok`, `f_gap_bad` |
| 17 | `enable` = 0 does not clear the parser | `enable_off` |

## 7. Calls made

`DESIGN.md` was silent or open on each of these:

1. Own UART receiver instead of `uart_rx`, for the reason in section 2.
2. A failed try is rescanned from the byte after its `C3`, with a 32-entry
   buffer. "Look for the next `C3`" alone loses a good frame when a false or
   truncated start has already taken some of its bytes.
3. What counts as one error (3.4). Stray bytes outside a frame count in
   `err_frame`: otherwise a frame whose `C3` was damaged would not be counted.
   Damaged frames in a row may be under-counted.
4. An unknown type counts as unknown only if its CRC is right; else `err_crc`.
5. The 20 ms gap is idle line time between two characters, and one parameter.
6. "Tick of arrival" is the tick at which the first byte is complete, 82.5 us
   after its start edge at the default rate.
7. An `enable` input. Section 8 says every item in it is off by default, so
   the register that drives it should reset to 0.
8. A `clear` strobe, named as in `emg_stage`. Counters are 32 bits and wrap.
9. `link_state` is the whole byte, and `ms` and the range are passed on
   unjudged.
10. The buffer follows the block-RAM coding rule but is left to become LUT
    memory; a block RAM for 168 bytes would be waste.
11. CRC failures quiet 4 + N positions for known types but 20 for unknown
    ones, whose length byte cannot be checked against anything.
12. Rules for the sender, to go in the Python docstring: send a frame without
    pauses; if a frame is broken off, leave the line idle for at least one
    character; keep the pin high while the UART takes it over; read the clock
    just before a TIME frame, with the transmitter idle, since the FPGA stamps
    the frame's first byte; repeat RANGE, TIME and LINK messages that matter,
    because the FPGA sends no answer.

Believed wrong or missing in `DESIGN.md` (not edited):

- Section 8 does not give the byte order of the fields, the longest payload,
  the gap limit, the resynchronising rule, or what happens to unknown types.
- Section 8 gives no meaning for LINK states above 1 or `ms` above 999.
- Section 3 says `t_cap` of a TIME record is the "tick of arrival" without
  saying of what: it should name the first byte, with the 82.5 us.
- The ESP cannot learn that a message was refused: STATUS carries `ack_off`
  but no message or error counts. Say that messages are to be repeated, or add
  a count to STATUS.
- Section 5.7: a range request "replaces or queues behind" the noted range.
  M6B needs to know which.
- Section 6 leaves `sdio_d` and `esp_ready` out of the list of input pad
  flops; the board top being written has one on each `sdio_d` line. Either
  works here.
- Section 10 asks for every memory to infer block RAM; very small ones should
  be exempt.
