# M6B brief: backfill, card and status policy (`stream_ctrl`)

## 1. Purpose

`stream_ctrl` is the one module that holds policy. It decides when the link may
send, which old bytes ring reader A sends again, when a card session runs on
reader B, and it produces the TIME and STATUS records. It moves no record bytes
of the ring itself: it only starts and stops the two readers.

Sources: `DESIGN.md` 2, 3, 4.2, 5.3 to 5.5, 5.7, 8, 10; `briefs/M4.md` 3.1 and
3.3; `briefs/M2.md`; the headers and code of `ring_top.sv`, `ring_rd.sv`,
`sd_spi_writer.sv`, `rec_mux.sv`, `backchan_rx.sv`. Where this brief is more
exact than `DESIGN.md`, follow the brief; section 7 lists each such place.

## 2. Files

| File | What |
|---|---|
| `fpga/rtl/rev1/stream_ctrl.sv` | `stream_ctrl`, and its helper `stream_ctrl_src` (one small record source) |
| `fpga/sim/tb_rev1_stream_ctrl.sv` | the testbench, with its stand-ins (prefix `sc_`) |
| `fpga/sim/rev1/tb_rev1_stream_ctrl.f` | manifest |
| `tools/rev1/check_stream_ctrl.py` | judges the TIME and STATUS records |

All four are new. No existing file changes.

## 3. Modules

### 3.0 Rules

**Offsets** are 32 bits and wrap. Define once and use everywhere:

```
d = x - y                        32 bits, registered before it is judged
x is ahead of y      <=>  !d[31] && d != 0
x is at or ahead     <=>  !d[31]
x is behind y        <=>  d[31]
```

Never compare two offsets with `<`. This is right only while they are less than
2^31 apart, and at 568 kB/s the stream covers 2^31 bytes in **63 minutes**. An
outage, or a time without any ACK, can last longer. So every offset this module
keeps and compares is dragged along with `oldest_off` ("ageing", 3.3).
`ack_off` is the exception: it is only reported, never compared. `rda_cur` belongs to
the reader and cannot be dragged along; a run whose offset gets too old is marked
stale (3.4).

**Timing words.** "Clock T" is the interval between two rising edges. A register
set by the edge that ends clock T shows its new value in clock T+1. A strobe "in
clock T" is high during T. Every output strobe is a flip-flop, one clock wide.

**Bookkeeping always runs; `enable` gates only actions.** With `enable` low:
`link_en` is 0, reader A is not started (and is stopped if running), no session
opens, no TIME or STATUS record is made. Drops, ACK, RANGE, LINK and TIME
messages are still taken into the registers.

### 3.1 Ports

```systemverilog
module stream_ctrl #(
    parameter int CLK_HZ    = 96_000_000,  // ticks per second, for the wall clock; a multiple of 1000
    parameter int TAIL_CLKS = 192_000      // 2 ms: after streaming stops, the last records are still on their way to the ring
) (
    input  wire        clk,               // 96 MHz
    input  wire        rst_n,             // synchronous, active low

    // settings (levels, from the register block)
    input  wire        enable,            // streaming is on
    input  wire        clear,             // strobe: zero backfill_lost and the n_ counters, nothing else
    input  wire [31:0] tick,              // free-running time base
    input  wire [1:0]  link_src,          // link up comes from: 0 always up, 1 LINK message, 2 link pin, 3 as 0
    input  wire        link_pin_inv,      // 0: pin low = up; 1: pin high = up
    input  wire [1:0]  sd_mode,           // 0 off, 1 record everything, 2 spill, 3 as 0
    input  wire [31:0] spill_ticks,       // how long down (or up again) before a spill session opens (or closes)
    input  wire [31:0] status_period,     // ticks between STATUS records; 0 = never
    input  wire        rng_go,            // strobe: take rng_from, rng_to as if a RANGE message had come
    input  wire [31:0] rng_from,
    input  wire [31:0] rng_to,

    // levels, already synchronised
    input  wire        link_pin,          // sdio_d[2]
    input  wire        esp_ready,         // high = the ESP can take a transfer

    // messages, from backchan_rx (same names there unless noted)
    input  wire        ack_stb,
    input  wire [31:0] ack_msg_off,       // backchan_rx.ack_off
    input  wire        range_stb,
    input  wire [31:0] range_from,
    input  wire [31:0] range_to,          // not included
    input  wire        time_stb,
    input  wire [31:0] time_unix_s,
    input  wire [15:0] time_ms,           // not range-checked by the sender
    input  wire [31:0] time_tick,         // tick at which the message's first byte arrived
    input  wire        link_stb,
    input  wire [7:0]  link_state,        // 0 down, 1 up, others ignored

    // link_tx
    output reg         link_en,           // sending makes sense
    input  wire        live_drop,         // one clock: a live record was not taken
    input  wire [31:0] drop_off,          // its offset, valid with live_drop
    input  wire [10:0] drop_len,          // its length, valid with live_drop

    // ring_top, status
    input  wire        ring_tested,
    input  wire        ring_ready,
    input  wire [1:0]  ring_chips,
    input  wire        ring_half,
    input  wire [1:0]  ring_test_fail,
    input  wire [31:0] wr_done_off,       // end of the last record completely written
    input  wire [31:0] oldest_off,        // oldest offset worth starting a reader at

    // ring_top, reader A (backfill). rda_follow is tied to 0 outside
    output reg         rda_start,
    output reg  [31:0] rda_from,          // held from rda_start on
    output reg  [31:0] rda_to,
    output reg         rda_stop,
    input  wire        rda_done,
    input  wire [31:0] rda_cur,
    input  wire        rda_skip,
    input  wire [31:0] rda_skip_from,
    input  wire [31:0] rda_skip_to,

    // ring_top, reader B (card). rdb_follow is tied to 1, rdb_to to 0 outside
    output reg         rdb_start,
    output reg  [31:0] rdb_from,
    output reg         rdb_stop,
    input  wire        rdb_busy,
    input  wire        rdb_done,
    input  wire [31:0] rdb_cur,

    // sd_spi_writer
    input  wire        sd_enable,         // the same level that drives its enable
    input  wire        card_present,
    input  wire        sd_init_ok,        // its init_ok
    input  wire        sd_busy,           // its busy
    input  wire        sess_open,
    input  wire [7:0]  sd_err,            // its err_code
    output reg         sess_start,
    output reg         sess_stop,
    output reg  [31:0] sess_s0_off,       // held from sess_start on
    output reg  [31:0] sess_unix_s,       // held from sess_start on; 0 = time not known
    output reg         sd_drain,          // reader B's bytes are to be thrown away (3.5)

    // counters of other modules, for STATUS only
    input  wire [31:0] live_drops,        // link_tx
    input  wire [31:0] ring_drops,        // ring_top
    input  wire [31:0] sd_sector,         // sd_spi_writer.next_sector
    input  wire [31:0] emg_overruns,      // emg_stage
    input  wire [31:0] emg_seq,           // rec_mux, for TIME

    // record source 2, TIME (DESIGN 4.2)
    output wire        tm_req,
    output wire [7:0]  tm_type,           // 4
    output wire [7:0]  tm_flags,          // 0
    output wire [15:0] tm_nch,            // 0
    output wire [31:0] tm_tcap,
    output wire [8:0]  tm_plen,           // 12
    input  wire        tm_gnt,
    output wire        tm_valid,
    input  wire        tm_ready,
    output wire [7:0]  tm_data,

    // record source 3, STATUS
    output wire        st_req,
    output wire [7:0]  st_type,           // 5
    output wire [7:0]  st_flags,          // 0
    output wire [15:0] st_nch,            // 0
    output wire [31:0] st_tcap,
    output wire [8:0]  st_plen,           // 32
    input  wire        st_gnt,
    output wire        st_valid,
    input  wire        st_ready,
    output wire [7:0]  st_data,

    // status, for the register block
    output reg  [31:0] ack_off,           // the last ACK accepted, as sent
    output reg  [31:0] bf_from,           // backfill range [bf_from, bf_to)
    output reg  [31:0] bf_to,
    output reg         bf_pending,        // the range is not empty
    output reg         q_pending,         // a RANGE is waiting
    output reg  [31:0] q_from,
    output reg  [31:0] q_to,
    output reg  [31:0] backfill_lost,     // bytes asked for or dropped that can no longer be sent; wraps
    output reg  [31:0] n_ranges,          // ranges taken: started by a drop or moved out of the queue
    output reg  [31:0] n_replaced,        // queued ranges overwritten by a newer one
    output reg  [31:0] n_clipped,         // ranges that were cut, each counted once
    output reg  [31:0] n_sess,            // card sessions opened
    output reg  [31:0] n_sess_err,        // card sessions that ended with sd_err not 0
    output reg  [31:0] n_ignored,         // messages not acted on (3.8)
    output wire [31:0] state              // 3.7
);
```

**Reset:** every register and output 0, except the internal `link_msg` = 1.
There is no memory in this module.

**Elaboration check** (`generate if` with `$error`, as in `ring_top.sv`):
`CLK_HZ % 1000 == 0`, `CLK_HZ >= 96_000`, `TAIL_CLKS >= 16`.

**Wiring, for M7** (put it in the module header too):

| Net | Value |
|---|---|
| `rec_mux` sources | `{st_*, tm_*, sens_*, emg_*}`: TIME is index 2, STATUS 3 |
| `ring_top.rda_follow`, `rdb_follow`, `rdb_to` | 0, 1, 0 |
| `ring_top.rdb_ready` | `sd_spi_writer.d_ready \|\| sd_drain` |
| `sd_spi_writer.d_valid` | `rdb_valid && !sd_drain` |
| `sd_spi_writer.sess_s0_off`, `sess_unix_s` | from here |

`sd_spi_writer.init_go`, `sector_load` and `enable` come from the register block,
not from here.

### 3.2 Link state

```
src_up  = link_src == 1 ? link_msg
        : link_src == 2 ? (link_pin == link_pin_inv)
        :                 1
link_en <= enable && src_up
```

`link_msg`: on `link_stb`, state 1 sets it, state 0 clears it, any other value is
ignored (3.8). It is 1 after reset, so an ESP that never sends LINK does not block
the link.

**Outage timer.** `down = !src_up || !esp_ready`. Registers `lk_down`, `lk_long`,
`lk_cnt[31:0]`:

| Condition, first match | Next |
|---|---|
| `!enable` | all three 0 |
| `down != lk_down` | `lk_down <= down; lk_cnt <= 0; lk_long <= 0` |
| `lk_cnt >= spill_ticks` | `lk_long <= 1`, count holds |
| else | `lk_cnt <= lk_cnt + 1` |

`down_long = lk_down && lk_long`; `up_long = !lk_down && lk_long`. If `down` changes in
clock T, `*_long` is first high in clock T + `spill_ticks` + 2. A ready line that
only blinks between transfers never gets there.

**Backfill does not look at `esp_ready`.** That line drops between transfers in
normal running; `link_tx` then simply stops taking bytes and reader A waits. "The
link is up" in 3.3 and 3.4 means `link_en`.

### 3.3 The range engine

All writes to `bf_*`, `q_*`, `ack_*` go through one small engine that does one job at a
time in three clocks, so two events can never collide and no path holds more
than one 32-bit subtract.

**Capture registers.** Each input strobe sets a flag and stores its fields:
`drp` (offset, length), `ack`, `msg` (RANGE), `inj` (`rng_go`), `fin` (reader A done: this
is state `A_DONE` of 3.4). The engine clears the flag when it picks the job; a
strobe in that same clock sets it again. Drops come at least 28 clocks apart
(the shortest record); the others must be at least 32 clocks apart per kind.
In simulation only (`translate_off`), `$fatal` if a strobe finds its flag still set
and not being cleared.

**Steps**, repeated for ever:

| Step | Does |
|---|---|
| `E_PICK` | choose the job (table below), register its operand `p`, `x_from`, `x_to`, `wd_q <= wr_done_off`, and whether the job works on the range (`bf`) or the queue (`q`) |
| `E_SUB` | register `d_from = p - r_from`, `d_to = p - r_to`, `d_len = r_to - r_from` (r = `bf` or `q`), `d_ack = p - ack_eff`, `d_wd = p - wd_q`, `d_x = x_to - x_from` |
| `E_ACT` | change the registers |

**Jobs, highest priority first:**

| Job | Picked when | `p` | `E_ACT` |
|---|---|---|---|
| `DROP` | drop flag | `off + len` (= `x_to`; `x_from` = `off`) | `ring_ready` low: `backfill_lost += len`, nothing else. Nothing pending: range = `[x_from, x_to)`, pending, `n_ranges` + 1, `bf_cut` = 0. Else if `p` ahead of `bf_to`: `bf_to <= p` |
| `DONE` | `A_DONE` | `rda_cur` | reader state to `A_IDLE`. If pending and not `a_stale`: `p` at or ahead of `bf_to`: `bf_from <= bf_to`, not pending. Else if `p` ahead of `bf_from`: `bf_from <= p` |
| `ACK` | ACK flag | the offset | `ring_ready` low: `ack_off <= p`, nothing else. `p` ahead of `wd_q`: ignore (3.8). Else `ack_off <= p`; if `p` ahead of `ack_eff`: `ack_eff <= p`; if pending and `p` ahead of `bf_from`: at or ahead of `bf_to`: `bf_from <= bf_to`, not pending; else `bf_from <= p` |
| `PROM` | `q_pending`, nothing pending, `A_IDLE` | `wr_done_off`, on `q` | queue emptied. End clip: if `p` behind `q_to` the end becomes `p`. If then nothing is left (`p` behind `q_to` and `p` not ahead of `q_from`): no range. Else range = `[q_from, end)`, pending, `n_ranges` + 1, and the round robin restarts at turn 0, so the new range is aged before it can be started. Count a cut (below) |
| `MSG`, `INJ` | flag | - | `x_to` not ahead of `x_from`: ignore (3.8). Else into the queue; if it was occupied, `n_replaced` + 1; `q_cut` = 0 |
| `AGE_B` | turn 0, pending, `A_IDLE`, or `A_STOP` with `a_stale` | `oldest_off` | if `p` ahead of `bf_from`: cut. `p` at or ahead of `bf_to`: lost += `d_len`, `bf_from <= bf_to`, not pending. Else lost += `d_from`, `bf_from <= p` |
| `FOLLOW` | turn 0, pending, `A_RUN` or `A_STOP`, and `AGE_B` not picked | `rda_cur` | if `p` ahead of `bf_from` and behind `bf_to`: `bf_from <= p` |
| `AGE_Q` | turn 1, `q_pending` | `oldest_off`, on `q` | as `AGE_B`, on the queue |
| `AGE_K` | turn 2 | `oldest_off` | if `p` ahead of `ack_eff`: `ack_eff <= p` |
| `START` | turn 3, pending, `A_IDLE` | `wr_done_off` | if `link_en`, `ring_ready` and `p` ahead of `bf_from`: start reader A (3.4) |

- The four turns go round robin, one step each time no event is waiting. A turn
  with nothing to do still takes its three clocks.
- A RANGE always passes through the queue. With nothing pending, `PROM` moves it on
  at the next pick, before a second RANGE can be picked. "None pending" also means
  reader A idle: a range taken while the reader is still finishing an old one
  would be moved by the old one's `rda_cur`.
- **Cuts.** `bf_cut` and `q_cut` say whether this range has been counted already. A cut
  adds 1 to `n_clipped` only if the flag is 0, and sets it. `PROM` copies `q_cut` to
  `bf_cut`. Only bytes cut at the **front** (older than the ring) are lost. Bytes
  beyond `wr_done_off` never existed and are not counted.
- A **drop** is never clipped to `wr_done_off`: it is reported before the ring has
  finished writing that record. `START` waits instead.
- `ack_eff` (internal) = the later of all accepted ACKs and `oldest_off`. It is where a
  spill session starts.
- An ACK does not touch the queue.
- **Lost bytes** have two adders that never share a clock: `lost_skip` (3.4) and
  `lost_cut` (from this engine, amount registered first). `backfill_lost` is their
  registered sum, at most 4 clocks behind the event.

Longest wait of a drop for its `E_ACT`: 6 clocks.

### 3.4 Reader A

What `ring_rd` does (read from its code): `start` is taken only when idle and not
together with `stop`; `stop` is remembered only while `busy`; it is obeyed after the
record being sent; `done` is high in the first clock in which `busy` is low, once per
start, for a stop too; `cur` is then where to resume.

| State | Does | Next |
|---|---|---|
| `A_IDLE` | | job `START`: `rda_start <= 1; rda_from <= bf_from; rda_to <=` the earlier of `bf_to` and `p` ; to `A_GO` |
| `A_GO`, `A_SET` | one clock each: `rda_cur` still shows the last run | `A_RUN` |
| `A_RUN` | `rda_done`: to `A_DONE`. Else if `!link_en`, or not pending, or `bf_from` is ahead of `rda_cur` (an ACK overtook the reader), or `a_stuck`: `rda_stop <= 1` | `A_STOP` |
| `A_STOP` | wait; no second stop | `rda_done`: `A_DONE` |
| `A_DONE` | `rda_cur` is steady | job `DONE`: `A_IDLE` |

| Clock | Event |
|---|---|
| D | `E_ACT` of `START` |
| D+1 | `A_GO`, `rda_start` high |
| D+2 | `A_SET`, `rda_busy` high, `rda_cur` = `rda_from` |
| D+3 | `A_RUN`; the registered compare "`bf_from` ahead of `rda_cur`" now holds the values of D+2 |
| D+4 | earliest `rda_stop` |

- `A_SET` is needed: without it the compare uses the last run's `rda_cur` and stops
  every new run.
- A stop never needs undoing. If the link comes back while the reader is still
  finishing, wait for `rda_done`, then `START` runs again from `bf_from`.
- What a drop added during a run is not in `rda_to`; it stays pending after `DONE` and is
  the next run.
- `rda_to` is limited to `wr_done_off` so that the reader never waits for data with
  the link's backfill port held.
- **A stuck reader.** The link may stop taking bytes while `link_en` stays high (`esp_ready`
  low). Reader A then holds one record and cannot obey a stop, and the range would
  grow past 2^31 bytes and be judged the wrong way round. So `d_old = oldest_off -
  rda_cur` is registered, and `a_stuck` is `d_old[31:30] == 01` (2^30 to 2^31 - 1). In
  `A_RUN` it stops the reader; in `A_RUN` or `A_STOP` it sets `a_stale`, which the next
  `START` clears. While `a_stale`, `AGE_B` also runs in `A_STOP` (bytes passed go to
  `backfill_lost`) and `DONE` does not look at `rda_cur`. The one record still in the
  reader's buffer may be **both sent and counted as lost**. 2^30 leaves room: the range
  is at most 2^30 plus the ring size long when it starts to age.
- `rda_skip`: `lost_skip += rda_skip_to - rda_skip_from` (difference registered first).
  Reader B's skips are not counted here; `ring_top.rdb_lost` has them.

### 3.5 Card sessions

What `sd_spi_writer` does (read from its code): `sess_start` is looked at only in its idle
state, with `enable`, `init_ok`, `err_code` 0 and no session; at any other time it is
**silently ignored**. `sess_open` rises one clock after it. `d_ready` is low until the
header sector has been written and low for good once a session has ended. A
`sess_stop` pads and closes, and `sess_open` falls when the card has finished, up to
0.5 s later. On an error `sess_open` falls in the same clock in which `err_code`
becomes non-zero.

So the order is fixed:

> **Open:** `sess_start` first; reader B is started only after `sess_open` is seen.
> **Close:** `rdb_stop` first; `sess_stop` only after `rdb_done`, when the last whole
> record has been taken.
> **Session lost:** `rdb_stop` and `sd_drain` together. Reader B finishes the record it
> is sending before it stops, and the writer will never take those bytes, so
> without the drain reader B would stay busy for ever.

`card_ok = sd_enable && card_present && sd_init_ok && sd_err == 0 && !sd_busy && !sess_open`

`want1 = enable && sd_mode == 1`; `want2 = enable && sd_mode == 2 && down_long`

| Code | State | Does, first match wins |
|---|---|---|
| 0 | `C_OFF` | `(want1 \|\| want2) && card_ok && ring_ready && !rdb_busy`: remember the mode in `c_mode`; `sess_s0_off <=` (mode 1) `wr_done_off`, (mode 2) `ack_eff`; `sess_unix_s <=` the second, or 0; `sess_start <= 1`; to `C_OPEN` |
| 1 | `C_OPEN` | `sess_open`: `rdb_start <= 1; rdb_from <= sess_s0_off; n_sess` + 1; to `C_REC`. 8 clocks without it: back to `C_OFF`, nothing counted |
| 2 | `C_REC` | (1) `!sess_open`: `rdb_stop <= 1; sd_drain <= 1`; error count; to `C_DRAIN`. (2) `sd_mode != c_mode`, or `c_mode == 2 && up_long`: `rdb_stop <= 1`; to `C_STOP`. (3) `!enable`: to `C_TAIL` |
| 3 | `C_TAIL` | (1) and (2, mode change only) as `C_REC`. (3) wait `TAIL_CLKS` clocks, then `end_off <= wr_done_off`; from then on, when `rdb_cur` is at or ahead of `end_off`: `rdb_stop <= 1`; to `C_STOP` |
| 4 | `C_STOP` | `!sess_open`: error count; `rdb_done` in this clock: `C_OFF`; else `sd_drain <= 1`, to `C_DRAIN`. Otherwise `rdb_done`: `sess_stop <= 1`; to `C_CLOSE` |
| 5 | `C_CLOSE` | `!sess_open`: error count; to `C_OFF` |
| 6 | `C_DRAIN` | `rdb_done`: `sd_drain <= 0`; to `C_OFF` |

"Error count": `n_sess_err` + 1 if `sd_err != 0`. The card was error-free at the
start, so a non-zero code belongs to this session. A session that ends because
`sd_enable` fell is not an error.

| Clock | Opening | Clock | Closing |
|---|---|---|---|
| O | decision in `C_OFF` | S | decision in `C_REC` |
| O+1 | `sess_start`, header fields valid | S+1 | `rdb_stop` |
| O+2 | `sess_open` | ... | the record in hand is finished |
| O+3 | `rdb_start` | F | `rdb_done` |
| O+4 | `rdb_busy`; earliest `rdb_stop` | F+1 | `sess_stop` |

- **`C_TAIL`**: when streaming stops, the last records are still in `rec_mux`, in the
  ring's FIFO, or waiting for a busy card. Stopping at once would leave them off
  the card. If `enable` returns during the tail, the session still closes and a new
  one opens.
- After an error a new session waits for `card_ok`, that is for a new `init_go` from the
  register block. In mode 1 it starts at the `wr_done_off` of that moment.
- In mode 2 the session opens only on `down_long`. If the card becomes ready late in an
  outage it opens then.
- `ack_eff` is read directly: it is never behind `oldest_off` by more than one round of the
  engine, and never ahead of `wr_done_off`.

### 3.6 Wall clock

`sec[31:0]`, `ref_tick[31:0]`, `time_known`. `MS = CLK_HZ / 1000`.

| Clock | Does |
|---|---|
| T | `time_stb`: store `time_unix_s`, `time_tick`, and `time_ms` limited to 999 |
| T+1 | `prod <= ms * MS` (10 x 17 bits, 27-bit result) |
| T+2 | `sec <=` the stored second; `ref_tick <= time_tick - prod`; `time_known <= 1` |

In every other clock, when `time_known` and `tick - ref_tick >= CLK_HZ` (unsigned, difference
registered; take care not to count one second twice while the registered
difference is old): `sec + 1; ref_tick + CLK_HZ`. The message is about 1 ms old when the
strobe comes, so using `time_tick` and not `tick` matters. The clock runs with `enable`
low. `sess_unix_s = time_known ? sec : 0`.

### 3.7 TIME and STATUS records

**`stream_ctrl_src`** (helper, used twice):

```systemverilog
module stream_ctrl_src #(
    parameter int BYTES = 12
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               load,       // strobe; ignored while busy
    input  wire [8*BYTES-1:0] data,       // byte 0 at [7:0]; taken with load
    input  wire [31:0]        tcap,       // taken with load
    output wire               busy,       // s_req or bytes left
    output reg                s_req,
    output reg  [31:0]        s_tcap,
    input  wire               s_gnt,
    output reg                s_valid,
    input  wire               s_ready,
    output wire [7:0]         s_data      // low byte of a shift register
);
```

Load in clock L: `s_req`, `s_valid` and `s_data` = byte 0 in L+1. `s_req` falls at the edge that
ends the `s_gnt` clock and is **never withdrawn before that**, whatever `enable` does. Each
`s_valid && s_ready` shifts right by 8. `s_valid` falls after byte `BYTES`-1. The whole payload
is in flip-flops before `s_req` rises, as `DESIGN.md` 4.2 asks.

**TIME**: load in the clock of `time_stb` if `enable` and not busy. Bytes: `unix_s` u32, `ms` u16
(as sent), 0 u16, `emg_seq` u32 as it is in that clock. `t_cap` = `time_tick`.

**STATUS**: `st_cnt` is 0 while `!enable` or `status_period == 0`. Else, in a clock with
`st_cnt >= status_period - 1`: `st_cnt <= 0` and load, if not busy; otherwise `st_cnt + 1`. So
with `enable` first high in clock T the first load is in clock T + `status_period` - 1, and
then every `status_period` clocks exactly. A load that finds the last record still
waiting is passed over; the next one comes a period later. `t_cap` = `tick` in the load
clock. All eight words are sampled in that one clock:

`ack_off`, `oldest_off`, `live_drops`, `ring_drops`, `backfill_lost`, `sd_sector`, `state`, `emg_overruns`

**The state word** (all bits live; also the port `state`):

| Bits | Meaning |
|---|---|
| 0 | `link_en` |
| 1 | `esp_ready` |
| 2 | `src_up`: the link's source says up, whatever `enable` is |
| 3 | `enable` |
| 4 | `bf_pending` |
| 5 | reader A running: not `A_IDLE` |
| 6 | `q_pending` |
| 7 | `ring_ready` |
| 9:8 | `ring_chips` |
| 10 | `ring_half` |
| 11 | `ring_tested` |
| 13:12 | `ring_test_fail` |
| 15:14 | `sd_mode` |
| 18:16 | card state, the code of 3.5 |
| 19 | `card_present` |
| 20 | `sd_init_ok` |
| 21 | `sess_open` |
| 22 | `down_long` |
| 23 | `time_known` |
| 31:24 | `sd_err` |

### 3.8 Counters

32 bits, wrap. `clear` wins over an increment in the same clock and does not touch
ranges, `ack_off`, sessions or the clock. `n_ignored` counts: an ACK ahead of
`wr_done_off`; a RANGE (message or `rng_go`) whose end is not ahead of its start; a LINK
state above 1; a TIME message with no TIME record because the last one was still
waiting (the clock is still set). If two of these fall in one clock, one count is
enough. A TIME message with `enable` low is not counted.

## 4. Corner cases

1. Drop with nothing pending; contiguous drops; a drop with a gap before it (the
   range then covers the gap too, and those records go out twice).
2. Drop reported before `wr_done_off` has passed it: `START` waits.
3. Drop during a run, during `A_STOP`, and in the clock of `rda_done`.
4. Drop, ACK, RANGE message and `rng_go` in the same clock: all are taken.
5. Link down in the clock of `rda_start`, during a record, and in the clock of
   `rda_done`; down and up again before the reader has stopped.
6. ACK behind the range, at `bf_from`, inside, at `bf_to`, ahead of it, ahead of
   `wr_done_off`; inside while the reader is before it; ahead while it runs, followed
   at once by a new drop.
7. RANGE with `to` = `from`, `to` behind `from`; partly and wholly older than the ring; partly
   and wholly beyond its end; `to` inside a record (reader A ends past `rda_to`).
8. Range pending or queued while the ring moves past its start, and past its end.
9. An outage of more than 2^31 bytes, and more than 2^31 bytes with no ACK. The same
   with reader A stuck on a record: `link_en` high or falling, the range emptied and
   made anew.
10. `ring_ready` low: drops are lost bytes; the ring being emptied (`oldest_off` jumps to
    `wr_done_off`) with a range pending: all of it is lost.
11. `spill_ticks` 0; the ready line blinking; `enable` falling while the timer runs.
12. `sess_start` ignored by the writer; session lost in `C_REC`, `C_TAIL`, `C_STOP` and `C_CLOSE`;
    lost while reader B is blocked in mid-record; lost in the clock of `rdb_done`.
13. `sd_mode` 1 to 2, 2 to 1, 1 to 0 in mid-session; streaming stopped with a slow card;
    `enable` back during the tail.
14. TIME with `ms` 999, 1000 and 65535; a second TIME message earlier than the clock;
    `tick` wrapping between messages.
15. `status_period` 0, 1 and changed while running; `enable` falling with `st_req` high.
16. `clear` in the clock of an increment.

## 5. Tests

Rules as in the M3 brief, section 5: 1ns/1ps, half period 5.208 ns, inputs change
on the falling edge, `chk(cond, name)`, a fixed number `EXPECTED_CHECKS`, `$fatal` on any
failure, a watchdog. `$random(seed)` only; `{$random(seed)} % n` for 0 to n-1.

### 5.1 The bench

Instance: `CLK_HZ` 96_000 (a second is 96,000 clocks), `TAIL_CLKS` 400. The bench's
records are 64 bytes at multiples of 64, which fits 2^32.

**`sc_reader`** (twice). Behaves as `ring_rd`: `busy` one clock after `start`; `done` one clock
when `busy` falls; remembers `stop`; moves `cur` by 64 per record, one record per
`rate` clocks while its `gate` is high; with `gate` low in mid-record it stays busy, also after
a stop. With `cur` not a multiple of 64 it reports a skip to the next multiple; more
than 128 bytes behind `oldest_off`, a skip to `oldest_off`; neither past `to`. A switch makes it skip
a given number of records. It counts a **breach** and prints it for: `start` while busy; `start`
with `stop`; for reader A, `from` not behind `wr_done_off`, `to` ahead of it, or `to` not ahead of `from`.

**`sc_card`**. As `sd_spi_writer`: `sess_open` one clock after a good `sess_start`; `d_ready` low for 200
clocks (header), then random; after `sess_stop`, `sess_open` falls in 300 clocks. Tasks:
error (code, `init_ok` 0, `sess_open` 0 in one clock), remove, make ready again, ignore the next
`sess_start`. `init_busy` makes it busy with no session, as at card start-up. Breaches: `sess_start` when not ready; `sess_stop` with no session or while reader B is
busy; `rdb_start` with no session. Reader B's `gate` = `d_ready || sd_drain`.

**Ring and link.** A producer makes a record every `GAP` clocks: with `link_en && esp_ready` it is
sent live, otherwise `live_drop`; 60 clocks later `wr_done_off` moves past it. `oldest_off` stays within
`RS` = 1 MiB of it, moving in steps of 4,096. A map with one bit per record says "sent live",
"sent by A", "on the card".

**`walk`**: a reset device starts at offset 0. To reach `FFFF_xxxx`, move `wr_done_off` and
`oldest_off` together in steps of `4000_0000` with 40 clocks between them, so that ageing keeps
up. One jump of 2^31 or more would be wrong use.

**`rec_mux`** is the real one. Source 0 is a small generator of 8-byte RAW16 payloads, so that
`emg_seq` moves and TIME and STATUS have to wait; source 1 is idle.

Monitors, always on, each one check at the end:

| Check | Pass condition |
|---|---|
| `m_breach` | no breach by any stand-in |
| `m_strobe` | every output strobe is one clock wide |
| `m_off` | with `enable` low for more than 2 clocks: `link_en` 0, no `rda_start`, no `sess_start`, no new `tm_req` or `st_req` |
| `m_src` | `*_req` held to `*_gnt`; `*_tcap` steady from request to last byte; `*_valid` high in every `*_ready` clock |
| `m_bf` | while pending, `bf_from` is behind `bf_to`, and `bf_to` never goes back within one range |

### 5.2 Directed cases

"Start(x, y)" = exactly one `rda_start` with that `from` and `to`, within 64 clocks of the last
condition. W = `wr_done_off`, O = `oldest_off`. **Cases `b_` and `k_` run twice: near offset
`0001_0000`, and after `walk` placed so that the range in each of them contains
offset 0.** Every case also checks the change of each counter, zero included.

| Case | Stimulus | Pass condition |
|---|---|---|
| `b_one` | one drop at X, before W has passed it | no start until W is past X; Start(X, X+64); then not pending; `n_ranges` + 1 |
| `b_burst` | link down, 10 drops, link up | no start while down; one range, Start(first, last + 64) |
| `b_during` | drop while A runs (gate low) | first run keeps its `to`; then Start(end of run 1, end of drop); `n_ranges` + 1 in all |
| `b_down` | link down after 3 of 10 records, later up | one `rda_stop` within 4 clocks; `bf_from` = `rda_cur`; Start(`rda_cur`, end); each record sent once; `bf_from` follows `rda_cur` while the reader runs |
| `b_flap` | down and up again while the reader holds a record | one stop, one new start, nothing sent twice |
| `k_behind`, `k_in`, `k_ahead` | ACK with the link down | unchanged; `bf_from` = ACK; not pending and no start when up. `ack_off` right each time |
| `k_run` | ACK 4 records ahead of a running A | stop, then Start(ACK, end) |
| `k_empty` | ACK past `bf_to` while A runs, then a drop at once | the new range is exactly the drop |
| `k_bad` | ACK = W + 64 | `ack_off` and range unchanged, `n_ignored` + 1 |
| `b_range` | RANGE with none pending; a second; a third, and the same with `rng_go` | first runs; second waits; third replaces it, `n_replaced` + 1; then the third runs |
| `b_same` | drop, ACK, RANGE and `rng_go` in one clock | all taken |
| `b_empty` | `to` = `from`; `to` behind `from` | nothing pending, `n_ignored` + 2 |
| `b_old` | RANGE from O - 1024 to O + 256; then O - 1024 to O - 512 | Start(O, O + 256), lost + 1024, `n_clipped` + 1; no start, lost + 512, `n_clipped` + 1; the first one at each of the 12 clock phases of the round robin |
| `b_end` | RANGE from W - 128 to W + 4096; then from W + 64 on | Start(W - 128, W), lost + 0, `n_clipped` + 1; no range, `n_clipped` + 1 |
| `b_age` | link down, range and queue pending; O moves past both starts, then past one end | `bf_from` = O and `q_from` = O; lost exact; each range counts one cut |
| `b_skip` | A told to skip 3 records | lost + 192 |
| `b_noring` | drop with `ring_ready` 0 | lost + 64, nothing pending; a pending range is not started until the ring is ready |
| `b_flush` | O jumps to W with a range pending | lost = the rest of it, not pending |
| `b_long` | link down, no ACK, one drop. Then 3 times: W moves on by `4000_0000`, a drop just below the new W, 40 clocks, O moves to W - `RS`, 40 clocks | never empty; `bf_from` = O at the end, lost = all that O passed over; link up: Start(O, `bf_to`). Then mode 2 and a long outage: `sess_s0_off` = O |
| `b_dis` | `enable` 0 with a range pending, then 1 | stop; no start; then resumes at `rda_cur` |
| `b_len` | drops of 28, 284, 1,024 and 2,044 bytes, then the same with `ring_ready` 0 | `bf_to` = offset + length; lost = the sum of the lengths |
| `b_block(0)` | A holds a record, `esp_ready` 0, `link_en` high; 6 times: W moves on by `2000_0000`, O to W - `RS`, a drop just below W. Then release | one stop; never empty; `bf_from` = O and lost exact while still stuck; then Start(O, W); the new run follows `rda_cur` again |
| `b_block(1)` | the same with `link_en` falling during the block | the same |
| `b_block2` | A stuck; ACK empties the range; O moves 3 * 2^30; a new drop; release | Start(the drop), nothing lost |
| `l_src` | each `link_src`, both polarities, LINK 0, 1 and 2 | `link_en` one clock after a pin change, two after `link_stb`; state 2 ignored |
| `c_off` | modes 0 and 3, card ready, long outage | no `sess_start` |
| `c_rec` | mode 1 | order of strobes and clocks as in 3.5; `sess_s0_off` = W; card map has every record from there on |
| `c_ign` | the writer ignores one `sess_start` | tried again, no `rdb_start` before `sess_open`, `n_sess` + 1 |
| `c_tail` | `enable` 0 with B 20 records behind | every record is on the card; then `rdb_stop`, `rdb_done`, `sess_stop` in that order |
| `c_mode` | 1 to 0, 1 to 2, 2 to 1 in mid-session | closes at once at a record boundary |
| `c_spill` | mode 2, `spill_ticks` 500: down 400, up, down long, up 400, down, up long; down by pin, then by `esp_ready` | opens once and closes once per case: `sess_start` and `rdb_stop` 500 to 510 clocks after the edge that counts (and `sess_stop` right after `rdb_done`); `sess_s0_off` = the later of last ACK and O (one case each); an older ACK is reported but does not move the session start back |
| `c_err` | error with B blocked in mid-record; then removal | `rdb_stop` and `sd_drain`; B gets idle; `n_sess_err` + 1 each; nothing opens until ready again; then a new session |
| `c_err2` | session lost in `C_TAIL`, `C_STOP`, `C_CLOSE`, and in the clock of `rdb_done` | back to `C_OFF`, one error counted, never a stuck B |
| `c_ready` | mode 1 with, one at a time: no ring, writer busy, no card, `init_ok` 0, `sd_enable` 0, reader B busy | no `sess_start`; one session when all are good |
| `c_tail2` | mode 2, `spill_ticks` 50, streaming off and on again during a tail that the card holds up | no `rdb_stop` until `rdb_cur` reaches `end_off`; every record on the card |
| `c_dis` | `sd_enable` 0 in mid-session | drained, not counted as an error |
| `t_time` | TIME with `ms` 0, 999, 1000, 65535, under EMG load; one with `enable` 0; two in quick succession with `rec_mux` held off | records as listed; none; one record and `n_ignored` + 1 |
| `t_unix` | sessions before any TIME, after it, 2.5 s later, across a wrap of `tick` | `sess_unix_s` 0, then right to the second |
| `s_period` | period 3,000 for 20 records; 0; 1 (rate limited only by `rec_mux`) | spacing exactly 3,000; none for 20,000 clocks; no broken record |
| `s_words` | every input of STATUS and every state bit takes both values over the run | seen by a coverage register; all bits toggled |
| `x_clear` | `clear` with a drop loss in the same clock | all counters 0; range kept |

`s_words`: for each STATUS the bench writes its expected words from **its own** signals of the
load clock (the values sampled one clock before `st_req` is first seen high). The
inputs come from the bench; `ack_off`, `backfill_lost`, bits 0, 2, 4 to 6, 16 to 18, 22 and 23 may be read
from the ports, because the cases above judge them.

### 5.3 Random runs

Two runs, one from low offsets and one across 2^32, at least 8,000 records each, `GAP` 100, A one
record per 25 clocks. Every 0 to 4,000 clocks one of: pin down or up, `esp_ready` down or up, RANGE of a
random older part, ACK up to the highest offset below which the map is complete; in the second
run also a card error and restart. Mode 1 in the first run, mode 2 in the second. The total outage fits in the
1 MiB ring. Then link up, wait for the backfill to finish.

| Check | Pass condition |
|---|---|
| `r_all` | every record was sent live or by A |
| `r_lost` | `backfill_lost` 0 |
| `r_idle` | nothing pending, reader A idle |
| `r_card` | first run: every record is on the card |
| `r_cover` | at least 10 runs of A were stopped, 5 ranges queued, 3 sessions opened in the second run |

A third run has a 16 KiB ring and outages longer than that: every record not sent lies in bytes
that were reported lost (skip log of A plus the bench's own model of the cuts), and
`backfill_lost` equals their sum.

### 5.4 `check_stream_ctrl.py`

The bench writes `<outdir>/tb_rev1_stream_ctrl.bin` (every `prs_data` byte) and `.lst`, text, numbers in
hex:

```
T <t_cap> <unix_s> <ms> <emg_seq>
S <t_cap> <ack_off> <oldest_off> <live_drops> <ring_drops> <backfill_lost> <sd_sector> <state> <emg_overruns>
G <period>       from here on, S records are this far apart; 0 = not checked
E <number of T> <number of S>
```

T and S lines are written when the record is loaded, so they may be out of order with
each other; compare each kind on its own.

`python3 tools/rev1/check_stream_ctrl.py BIN LST` exits 0 only if:

1. `record.check` (add the script's folder to `sys.path`, `import record`) with `first_offset=0, first_seq=0,
   t_tx_zero=True` reports no error. **Do not pass `strict=True`**: it expects 28 payload bytes in STATUS.
2. Every TIME record: `flags` 0, `n_ch` 0, `payload_len` 12, bytes 6 and 7 zero, fields and `t_cap` equal to its T
   line. Unpack with `struct` `<IHHI`; name the field that differs.
3. Every STATUS record: `flags` 0, `n_ch` 0, `payload_len` 32, `<8I`, equal to its S line.
4. After `G p` with p not 0, the second and later S records are exactly p ticks apart (mod 2^32).
5. The numbers of T and S records equal the lines and the `E` line; at least 5 T and 25 S; an `E` line exists.
6. `emg_seq` of each TIME record is at most the number of EMG records before it in the file, and not lower
   than that of the TIME record before it.

`check_stream_ctrl.py selftest` builds a good set with `record.build`, then damages it one way at a time: each
field of T and S, `t_cap`, a missing record, an extra one, wrong spacing, a payload of 28 bytes, non-zero
padding in TIME, no `E` line. Each must be found, and the good set must pass.

### 5.5 End and manifest

At the end the bench checks the monitors, closes both files, and prints `ALL CHECKS PASSED` only if
`errors == 0 && checks == EXPECTED_CHECKS`; otherwise `$fatal(1)`.

`fpga/sim/rev1/tb_rev1_stream_ctrl.f`:

```
tb_rev1_stream_ctrl
fpga/sim/tb_rev1_stream_ctrl.sv
fpga/rtl/rev1/stream_ctrl.sv
fpga/rtl/rev1/rec_mux.sv
fpga/rtl/rev1/crc32_byte.sv
post: python3 tools/rev1/check_stream_ctrl.py selftest
post: python3 tools/rev1/check_stream_ctrl.py fpga/sim/rev1/build/tb_rev1_stream_ctrl.bin fpga/sim/rev1/build/tb_rev1_stream_ctrl.lst
```

Run: `./fpga/sim/run_rev1_sim.sh tb_rev1_stream_ctrl`. Then run it with three more
values of the bench's parameter `SEED`: compile it by hand into the scratch folder with
`-Ptb_rev1_stream_ctrl.SEED=n` and give it `+outdir=` that folder.

## 6. Mutations the tests must catch

On copies in the scratch folder; record which check failed.

| # | Break | Should be caught by |
|---|---|---|
| 1 | "Ahead" written as a plain unsigned `>` | second pass of `b_`, `k_` |
| 2 | No `AGE_B` | `b_age`, `b_long` |
| 3 | No `AGE_K` | `b_long` (its spill session), `c_spill` (O later than the ACK) |
| 4 | `rda_to` not limited to `wr_done_off` | `m_breach` |
| 5 | `A_SET` left out | `b_one` (needless stop), `b_down` |
| 6 | On `DONE` the range is dropped instead of kept from `rda_cur` | `b_down`, `r_all` |
| 7 | A drop during a run is forgotten, or `bf_to` is set to `rda_to` | `b_during`, `r_all` |
| 8 | A RANGE overwrites a pending range | `b_range`, `r_all` |
| 9 | RANGE taken while reader A is still stopping | `k_empty` variant with a RANGE instead of the drop |
| 10 | ACK beyond `wr_done_off` accepted | `k_bad` |
| 11 | Skips not added to `backfill_lost`; cuts at the end added to it | `b_skip`; `b_end` |
| 12 | Reader B started together with `sess_start` | `m_breach`, `c_ign` |
| 13 | `sess_stop` together with `rdb_stop` | `m_breach` |
| 14 | No `sd_drain` | `c_err` |
| 15 | No tail | `c_tail` |
| 16 | Spill timer not reset by a change of the link | `c_spill` |
| 17 | `esp_ready` left out of the outage | `c_spill` |
| 18 | `emg_seq` sampled at `tm_gnt` instead of `time_stb` | `T` lines |
| 19 | STATUS words read as they are sent, not sampled at load | `S` lines |
| 20 | `st_req` withdrawn when `enable` falls | `m_src` |
| 21 | Wall clock uses `tick` instead of `time_tick`, or ignores `ms` | `t_unix` (place one session within 100 clocks of a second's edge) |
| 22 | Two bits of the state word swapped | `S` lines |
| 23 | No stuck-reader rule, or one of its parts left out (the stop, the latch in `A_STOP`, `AGE_B` in `A_STOP`, `DONE` ignoring `rda_cur`, the clear on `START`) | `b_block` |
| 24 | `drop_len` cut to 8 or 10 bits | `b_len` |
| 25 | A part of the `C_OFF` condition, or `ring_ready` in `START`, left out | `c_ready`, `b_noring` |
| 26 | `up_long` ends the tail | `c_tail2` |
| 27 | An older ACK moves `ack_eff` back; `PROM` does not restart the turns; no `FOLLOW` | `c_spill`; `b_old`; `b_down` |

Mutations 18, 19 and 22 are found only in the `T` and `S` lines: the simulation alone
still prints `ALL CHECKS PASSED`. In a hand compile, run `check_stream_ctrl.py` on the
`.bin` and `.lst` files before counting a mutation as surviving.

## 7. Calls made

`DESIGN.md` silent or unclear; decided here:

1. **One range, taken literally** (5.7): a drop always extends `bf_to`, also over a gap. Records in the gap go
   out twice. See item 1 of the second list.
2. **A range request always queues behind** a pending range; nothing pending is ever replaced.
3. **Ageing**: offsets kept here follow `oldest_off`, because 2^31 bytes last only 63 minutes.
4. **An ACK ahead of `wr_done_off` is ignored** and counted. It can only come from before a reset, and
   would throw away a real range. `ack_off` is the last accepted ACK as sent, even if it is lower than
   the one before; the internal `ack_eff` never goes back.
5. **The clip at the end** of a range request is made when it becomes the range, not when it arrives, and
   does not count as lost.
6. **Drops with no usable ring** go straight to `backfill_lost`.
7. **Backfill runs on `link_en` alone**, not on `esp_ready`, which blinks in normal running.
8. **LINK**: assumed up until a message says otherwise; states above 1 ignored.
9. **`link_src` 0 (always up) and `sd_mode` 0** should be the reset values of the registers: section 8 says every
   item in it is off by default.
10. **`sd_drain`** added: reader B cannot stop in mid-record and a dead session takes no bytes.
11. **The tail**: when streaming stops the session closes only after the last records have reached the card
    (2 ms, then the reader catches up). A mode change closes it at the next record boundary.
12. **A session never restarts the card.** `init_go` stays with the register block.
13. **STATUS**: a period that falls due while the last record waits is passed over. First record one
    full period after `enable`.
14. **TIME record only while streaming**; the clock is always set. `ms` over 999 is reported as sent and counts as
    999 in the clock.
15. **`n_ignored`** added. The state word is defined in 3.7.
16. **After a card error in mode 1** the new session starts at the present end of the ring, as the package
    text says, although the ring may still hold what was missed.
17. **A stuck reader A** (3.4): after 2^30 bytes its run is given up as stale. The record it
    holds may be sent and also counted as lost.

For the owner of `DESIGN.md` (believed wrong or missing):

1. **5.7: one range is a weak spot.** A small RANGE for old data followed by a single live drop gives a range from
   the old data to now, up to the whole ring (32 MB), nearly all of it already delivered. If the spare
   link rate is low, the reader can be overtaken and the one record that was really missing is
   lost. A second pair of registers for drops that do not touch the range would cure it.
2. **8: ACK and RANGE offsets must be record boundaries.** The ring can only find a record again through its index: a
   start inside a record skips up to 64 KB, which is real loss after a careless ACK.
3. **5.7: with firmware that sends no ACK** (all firmware today), "oldest data not yet acknowledged" is
   the oldest data in the ring, so each spill session begins with up to 32 MB that was mostly
   delivered.
4. **5.4 does not say what happens to a backfill record `link_tx` has taken when `link_en` or `enable` falls.** There is no
   drop strobe for it, so it must be kept and sent later. To be agreed with the M5 owner.
5. **5.7: streaming off means the link is off**, so whatever is still pending at a stop stays in the ring until
   streaming starts again. An option to finish the backfill first would be useful.
6. **5.5: the interface needs the drain** (call 10), and `d_valid` has to be gated with it.
7. **5.5: "byte p is stream offset `sess_s0_off` + p"** fails after a reader skip (already noted in M4).
8. **3: the state word and the meaning of `ack_off`** are not defined there; 3.7 here can be copied.
9. **`tools/rev1/record.py` in strict mode wants 28 bytes in STATUS**; `DESIGN.md` 3 says 32 (already noted in
   M4, still so in the file). Its self-test uses 28 as well.
10. **5.3: `ring_top.stopped`** should be driven so that an override waits for both readers; it does so itself, but a
    session's tail (call 11) keeps reader B busy for a while after `enable` falls.

## 8. What was tried while writing this brief

A throwaway prototype of 3.2 to 3.5 ran in Icarus 13 against simple stand-ins: two random runs of
about 8,000 records with 200 link events each, the second across 2^32. No record was
missing, `backfill_lost` stayed 0, no stand-in was misused, the first run's card had every record
(tail included), and a session lost with the writer stalled drained and was counted. **Not
tried:** 3.6, 3.7, clipping, ageing of a long outage, the mutations, the check script, the real
ring, the real card writer (their behaviour here is read from their code), and `link_tx`, which
does not exist yet: its three drop signals are taken from the port list agreed in
`status/mac.md`. Nothing has been through Vivado.
