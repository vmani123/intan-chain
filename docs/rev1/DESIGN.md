# Rev1 FPGA design

The contract for the Rev1 board's FPGA code. `HANDOFF.md` says who does what;
`PLAN.md` lists the work packages. This file says what gets built and how the
pieces meet. **The Mac session owns this file.** Propose changes in your status
file; do not edit it from the desktop session.

Scope: SystemVerilog for the Spartan-7 (XC7S50-2CSGA324C), its testbenches,
simulation models and the Python used to check simulations. **Nothing under
`esp/` or `host/` is changed.** Where the ESP32 or the PC would have to change
later, this file only records what the FPGA expects of them.

---

## 1. What the board has, and what the design must do

| Interface | Pins (HDL ports, `fpga/boards/hdemg_rev1_pins.xdc`) | Use |
|---|---|---|
| 4 headstage ports A–D, LVDS | `afe_{csn,sclk,mosi,miso1,miso2}_{p,n}[3:0]` | One port active at a time: 2 × RHD2164 = 128 channels |
| Port select DIP switch | `conn_sel[3:0]`, high = on | Picks the active port |
| ESP32-C5 link | `qspi_sclk`, `qspi_cs_n`, `qspi_dq[3:0]`, `esp_ready` | Records out, as today (SPI slave HD, FPGA is master) |
| Spare ESP lines | `sdio_d[3:1]` | ESP → FPGA back channel (section 8). Inputs only |
| PSRAM, 16 MB | `buf_clk`, `buf_cs_n`, `buf_io[3:0]` | Ring buffer: every record is written here |
| microSD | `sd_clk`, `sd_cmd`, `sd_dat[3:0]`, `sd_cd_n` | Long recordings and overflow, SPI mode |
| IMU + magnetometer | `sens_sclk`, `sens_mosi`, `imu_cs_n`, `mag_cs_n`, `imu_miso`, `mag_miso`, `imu_int1`, `mag_int`, `imu_sync` | Motion records |
| Debug UART | `uart_rx`, `uart_tx` | Register access, text protocol of `CONTRACTS.md` section 4 |
| LEDs, reset, GPIO header | `led[2:0]`, `rst_btn` (active high), `gpio[25:0]` | Status; GPIO stays high impedance |

Requirements, from the project owner:

1. Every sample goes to the ESP **and** to the PSRAM in normal streaming. The
   ESP notices a dead radio too late to save anything, so the FPGA never waits
   to be told.
2. Sample to PC in 5 ms at the median. Today's raw path measures about 5 ms
   (FPGA 1.14 ms of it, almost all of that waiting to fill a 5-sample
   transfer), so nothing new may add more than tens of microseconds.
3. One compression codec, sample by sample, used for both the live stream and
   the card. A separate slow block codec was dropped: on the project's own
   study it gains a few percent for 128 ms of delay and 32 block RAMs.
4. The ESP can tell the FPGA the wall-clock time (its RTC) and that wireless is
   down, so traffic can be diverted to the card.
5. IMU and magnetometer readings in the same stream, same time base.
6. The existing Arty builds and their tests keep working, unchanged.

---

## 2. Architecture

One clock domain: 96 MHz from the 100 MHz oscillator through an MMCM, as in the
pin-check top. The FPGA drives the clock of every bus, so each bus clock is a
divided copy. Asynchronous inputs (`esp_ready`, `sdio_d`, `uart_rx`,
`conn_sel`, `sd_cd_n`, `imu_int1`, `mag_int`, MISO monitor) pass two-flop
synchronisers. The on-chip RHD2164 emulators (192 MHz) are the only second
domain and exist only when `WITH_EMU = 1`.

```
 headstage port ──► spi_master ─┐                        ┌──► ring_wr ──► PSRAM (always)
 (1 of 4, LVDS)    pattern_gen ─┴► emg_stage ─► rec_mux ─┤
                                    + fast_codec   ▲      └──► link_tx ──► ESP (live)
 IMU / magnetometer ──► sens_reader ───────────────┤              ▲
 ESP time message ──► stream_ctrl (TIME, STATUS) ──┘              │ backfill
                                                                  │
 PSRAM ──► ring_rd A ─────────────────────────────────────────────┘
       └─► ring_rd B ──► sd_spi_writer ──► microSD
 sdio_d (ESP) ──► backchan_rx ──► stream_ctrl ──► ring_rd A / B control
 uart ──► ctrl_regs (+ rev1_regs) ──► settings and counters for everything
```

**Live first, backfill behind.** `rec_mux` pushes each finished record to two
consumers at once. Neither can stall it: each decides at the first byte whether
it has room for the whole record, and if not drops that record and counts it.

- `ring_wr` writes every record to the PSRAM at the address its stream offset
  gives (section 3). This is the reliable copy.
- `link_tx` sends the record to the ESP at once. If the ESP is not ready for
  long enough that the link's buffers fill, live records are dropped **from the
  live path only** and `stream_ctrl` notes the range of offsets that never went
  out. When the ESP takes data again, new records go first and `ring_rd A`
  backfills the noted range from the PSRAM in the gaps. No mode switch, no
  hand-over point to get wrong; the PC orders records by offset.

A range can also be asked for from outside (section 8), which covers data the
ESP accepted and then lost.

`ring_rd B` feeds the card: everything while recording, or from the oldest
unsent data once the link has been down longer than a set time.

### Module list

| Module | File (`fpga/rtl/rev1/` unless noted) | Owner | Job |
|---|---|---|---|
| `hdemg_rev1_top` | `fpga/boards/` | Mac | Pins, MMCM, LVDS and tri-state buffers, pad flops, port select, optional emulators |
| `rev1_core` | | Mac | Everything at 96 MHz with single-ended ports; simulates in Icarus with no vendor cells |
| `spi_master` etc. | `fpga/rtl/rx/` (existing) | Mac | Reused. Two parameters added (section 9) |
| `emg_stage`, `fast_codec` | | Mac | Stage one sample, compress it or pass it raw |
| `rec_mux`, `crc32_byte` | | Mac | Wrap payloads into records: header, sequence, offset, checksum |
| `psram_qpi` | | Mac | PSRAM bus engine: start-up, short read and write bursts |
| `ring_wr`, `ring_rd`, `ring_arb` | | Mac | Ring writer, two readers, bus arbiter, boundary index |
| `link_tx` | | Mac | Live buffer, transfer assembly, QSPI shifter with variable length |
| `backchan_rx`, `stream_ctrl` | | Mac | Messages from the ESP; backfill, card and status policy |
| `sd_spi_writer` | | Desktop | Card start-up and streaming sector writes |
| `sens_reader` | | Desktop | IMU and magnetometer set-up and reads |
| `rev1_regs` | | Mac | New registers at `0x40`–`0x7F` |

---

## 3. The record (wire format, version 3)

Everything the FPGA produces is a **record**. Records are what go to the ESP,
into the PSRAM and onto the card, byte for byte the same. Little-endian.

| Offset | Size | Field | Meaning |
|---|---|---|---|
| 0 | 2 | `magic` | `0xA55A` |
| 2 | 1 | `type` | 0 RAW16 · 2 COMPRESSED · 3 SENSOR · 4 TIME · 5 STATUS (1 unused) |
| 3 | 1 | `flags` | bit0 pattern REALISTIC · bit1 codec enabled · bit2 KEYFRAME · others 0 |
| 4 | 4 | `seq` | counter per class: RAW16 and COMPRESSED share the frame counter; each other type has its own |
| 8 | 4 | `t_cap` | 96 MHz tick when the data was captured |
| 12 | 4 | `t_tx` | 96 MHz tick when the record entered a transfer to the ESP. **Zero in the PSRAM and on the card. Not covered by the checksum** |
| 16 | 2 | `n_ch` | EMG: channel count (128). SENSOR: device (0 IMU, 1 magnetometer). Others: 0 |
| 18 | 2 | `payload_len` | real payload bytes, 0–256 |
| 20 | 4 | `offset` | stream offset of this record's byte 0, mod 2^32 |
| 24 | P | payload | `payload_len` bytes, then zeros up to a multiple of 4 |
| 24+P | 4 | `crc32` | zlib CRC-32 of bytes 0 … 24+P−1, with `t_tx` taken as zero |

- Bytes 0–19 are the version-2 frame header of `CONTRACTS.md` section 1,
  unchanged. `offset` and `crc32` are new.
- Total length `L = 28 + P`, always a multiple of 4. A 128-channel RAW16 record
  is **284 bytes**. No record is longer.
- **Stream offset.** A 32-bit count of every byte of every record since reset.
  A record's PSRAM address is its offset mod the ring size (2^24), so "resend
  from offset X" needs no table. It is also how the PC spots gaps and
  duplicates.
- CRC-32 is the zlib one (reflected 0xEDB88320, init and final XOR all ones) so
  `zlib.crc32` checks it. Because `t_tx` is zero when the checksum is computed
  and is only filled in as the record leaves for the ESP, the link never
  recomputes a checksum.

Payloads:

| Type | Payload |
|---|---|
| RAW16 | `n_ch` × int16, channel order of `CONTRACTS.md` section 1 |
| COMPRESSED | Codec bitstream for one sample, at most 252 bytes (`docs/rev1/CODEC.md`, written by work package C1). A sample that does not shrink is sent RAW16 |
| SENSOR | The bytes read from the device, in bus order. `t_cap` is the tick of the data-ready edge |
| TIME | `unix_s` u32, `ms` u16, 0 u16, `emg_seq` u32 (the frame counter when the time message arrived). `t_cap` = tick of arrival |
| STATUS | `ack_off`, `oldest_off`, `live_drops`, `ring_drops`, `backfill_lost`, `sd_sector`, `state`: seven u32 |

KEYFRAME: the codec's state is reset before a keyframe and the keyframe itself
is always RAW16, so a decoder that lost records can start again at the next one.

---

## 4. Internal interfaces

All at 96 MHz, synchronous active-low `rst_n`, strobes one clock wide.

### 4.1 Push record stream (`rec_mux` → `ring_wr`, `link_tx`)

| Signal | Meaning |
|---|---|
| `prs_valid` | a byte is present this clock. May have gaps inside a record |
| `prs_data[7:0]` | the byte |
| `prs_sop` | with `prs_valid`: byte 0 of a record |
| `prs_eop` | with `prs_valid`: last byte of a record |
| `prs_len[10:0]` | total record length `L`; stable from `sop` to `eop` |
| `prs_off[31:0]` | the record's stream offset; stable from `sop` to `eop` |

There is no ready. A consumer decides at `sop` whether it has `prs_len` bytes
free; if not it ignores the record to `eop` and pulses its drop strobe.

### 4.2 Record source (payload producers → `rec_mux`)

`rec_mux` has `NSRC = 4` sources, fixed priority, lowest index first:
0 `emg_stage`, 1 `sens_reader`, 2 TIME, 3 STATUS. Port vectors are flattened
(`s_type[NSRC*8-1:0]` and so on); per source:

| Signal | Dir (source side) | Meaning |
|---|---|---|
| `s_req` | out | a record is ready. Held until `s_gnt` |
| `s_type[7:0]`, `s_flags[7:0]`, `s_nch[15:0]`, `s_tcap[31:0]`, `s_plen[8:0]` | out | header fields. Stable from `s_req` until the last payload byte is taken |
| `s_gnt` | in | one clock: this record is starting |
| `s_valid`, `s_data[7:0]` | out | payload bytes, exactly `s_plen` of them, in order, after `s_gnt` |
| `s_ready` | in | `rec_mux` takes the byte this clock (`valid && ready`) |

`rec_mux` writes the header (assigning `seq` and `offset`, `t_tx` = 0), the
payload, the zero padding and the CRC. `s_plen` = 0 is legal. A source must be
able to wait: `rec_mux` may be busy with another record for up to 300 clocks.

### 4.3 Pull record stream (`ring_rd` → `link_tx`, `ring_rd` → card)

`valid`, `ready`, `data[7:0]`, plus `sop`, `eop` and `len[10:0]` as in 4.1.
A byte moves when `valid && ready`. The card side ignores `sop`/`eop`/`len`.

### 4.4 PSRAM bus port (`ring_arb` → `psram_qpi`)

| Signal | Meaning |
|---|---|
| `init_done` | start-up finished; requests are honoured |
| `req`, `we`, `addr[23:0]`, `len[6:0]` | one burst of `len` bytes (1–`BURST_MAX`). Held until `gnt` |
| `gnt` | one clock: burst accepted |
| `wdata[7:0]`, `wpop` | write: the engine takes `wdata` when it pulses `wpop`; the next byte must be there the clock after |
| `rdata[7:0]`, `rvalid` | read: `len` bytes in order |
| `done` | one clock: chip select is high again and the next burst may be granted |

Rules the requester keeps: a burst never crosses a 1024-byte boundary
(`addr[9:0] + len ≤ 1024`). Rules the engine keeps: chip select low no longer
than `TCEM_CLKS`. The simulation model treats a breach of either as an error.

---

## 5. Module contracts

Exact port lists for the two desktop modules are fixed here because the Mac
session wires them in. Mac-side modules get their exact lists in
`docs/rev1/briefs/` as each work package starts.

### 5.1 `emg_stage` + `fast_codec`

- Takes the channel stream of `spi_master` / `pattern_gen` (`valid`, `ch`,
  `value`, `sample_done`; channels do **not** arrive in ascending order) into a
  two-sample ping-pong store, latching `tick` at `sample_done` as `t_cap`.
- With the codec off: offers a RAW16 record. With it on: runs `fast_codec` over
  channels 0–127 in ascending order, then offers COMPRESSED if the result is
  at most 252 bytes, otherwise RAW16.
- Keyframe every `key_interval` frames and on the first frame after the codec
  is enabled or counters are cleared.
- The codec's state advances on every frame while enabled, whatever the frame
  was sent as.
- Budget: codec pass at most 8 clocks per channel (1,024 clocks per sample),
  so it holds at the fastest sweep, 32.6 kS/s.
- A sample that completes while the previous one is still waiting for
  `rec_mux` is dropped and counted (`emg_overruns`).
- Bit-exact with `tools/rev1/codec_ref.py`, proven on committed vectors.

### 5.2 `psram_qpi`

- Start-up, in this order: wait 200 µs; send exit-quad (`F5h`, 4 lines, in case
  the part is still in quad mode from before a reconfiguration); reset-enable
  `66h`; reset `99h`; wait 100 µs; read ID `9Fh` and keep the bytes for a
  status register; enter quad `35h`; raise `init_done`.
- Bursts in quad mode: write `38h` + 24-bit address + data; read `EBh` +
  address + `RD_WAIT` (6) clocks + data.
- `div[3:0]`: bus clock = 96 MHz / (2·`div`). Default 2 (24 MHz).
- `rd_phase[3:0]`: input data is captured that many 96 MHz clocks after the
  rising bus-clock edge. Default 1. This is the same idea as `PHASE_SELECT` on
  the headstage link and exists so the read timing can be found on the bench.
- Every opcode, the wait count, `TCEM_CLKS` (default 336 = 3.5 µs) and
  `BURST_MAX` (default 32) are parameters, because none of them has been
  checked against the datasheet yet (section 11).
- Pins: `sclk`, `cs_n`, `dq_out[3:0]`, `dq_oe`, `dq_in[3:0]`.

### 5.3 `ring_wr`, `ring_rd`, `ring_arb`

- Ring size `2^RING_AW` bytes, `RING_AW` = 24 on the board; testbenches use
  12–16 so wrap and overwrite are reached in milliseconds.
- `ring_wr`: push stream in, whole-record admission into a 2,048-byte FIFO,
  written in bursts to `addr = offset mod 2^RING_AW`. Publishes
  `wr_done_off`, the end of the last record completely written. Maintains the
  **boundary index**: for each `2^IDX_SHIFT`-byte block (default 64 KB), the
  low bits of the first record offset that starts in it.
- `ring_rd` (two instances): `start` with `from_off` and `to_off` (or `follow`
  = keep going as data arrives); `stop`; reports `busy`, `cur_off`, `done`.
  Before each record it checks the header it read: `magic` correct **and**
  `offset` field equal to the offset it is reading **and** `payload_len` ≤ 256.
  If not, or if the writer is within `GUARD` (8,192 bytes) of overwriting it,
  it jumps forward to the next block's indexed record and adds the bytes
  skipped to `lost_bytes`. It never reads at or past `wr_done_off`.
- `ring_arb`: fixed priority writer > reader A > reader B, one burst at a time.

### 5.4 `link_tx`

- Live side: push stream in, whole-record admission into a 2,048-byte FIFO;
  pulses `live_drop` with the dropped record's offset and length.
- Assembles transfers of whole records, at most `MAX_XFER` = 1,420 bytes
  (five RAW16 records, inside one Wi-Fi packet), into `NSLOT` = 4 slots.
  Live records first; backfill records when no live record is waiting.
  A transfer closes when the next record would not fit, when it holds
  `xfer_recs` live records (register, default 5; 1 = lowest delay), or when it
  is older than `xfer_timeout` ticks.
- Shifter: the bus protocol of `qspi_master.sv` exactly (`WRDMA 0x23`, address,
  8 dummy clocks, data on 4 lines, then `WR_DONE 0x27`, then the gap), but the
  data length is the transfer's own, and bytes 12–15 of **each record** are
  replaced by the live tick as they leave. `qspi_div` is a register (default 6
  = 8 MHz, the bench-proven speed).
- `xfer_fixed` (register bit, default 0): pad every transfer with zero bytes to
  `MAX_XFER`, for firmware that wants one length.
- `link_en` input: when low (ESP says wireless is down) nothing is sent; live
  records then drop and are backfilled later.

### 5.5 `sd_spi_writer` (desktop)

SPI mode. The board top maps `sd_cmd` = MOSI, `sd_dat[0]` = MISO, `sd_dat[3]` =
chip select, `sd_dat[2:1]` high impedance.

```systemverilog
module sd_spi_writer #(
    parameter int CLK_HZ   = 96_000_000,
    parameter int INIT_DIV = 120,          // bus clock = clk / (2*DIV): 400 kHz during start-up
    parameter int FAST_DIV = 4             // 12 MHz afterwards
) (
    input  wire        clk,
    input  wire        rst_n,
    output wire        sd_sclk,
    output wire        sd_mosi,
    input  wire        sd_miso,
    output wire        sd_cs_n,
    input  wire        sd_cd_n,            // asynchronous, low = card present
    input  wire        enable,             // low: card idle, chip select high, clock stopped
    input  wire        init_go,            // strobe: run card start-up (again)
    input  wire        sess_start,         // strobe: write the session header sector, then take data
    input  wire        sess_stop,          // strobe: zero-fill the open sector, end the multi-sector write
    input  wire        sector_load,        // strobe, only when no session is open: next_sector <= sector_in
    input  wire [31:0] sector_in,
    input  wire [31:0] sess_s0_off,        // header fields, sampled at sess_start
    input  wire [31:0] sess_unix_s,
    input  wire [31:0] tick,
    input  wire        d_valid,            // raw stream bytes
    output wire        d_ready,
    input  wire [7:0]  d_data,
    output wire        card_present,
    output wire        init_ok,
    output wire        is_sdhc,
    output wire        busy,
    output wire        sess_open,
    output wire [7:0]  err_code,           // 0 = none; sticky until init_go
    output wire [31:0] next_sector,
    output wire [31:0] sectors_written,
    output wire [31:0] max_busy_ticks      // longest wait for the card, for sizing the ring
);
```

- Start-up: at least 74 clocks with chip select high; `CMD0`; `CMD8` (`0x1AA`);
  `CMD55`+`ACMD41` with the high-capacity bit until ready; `CMD58`. Cards that
  are not block-addressed (2 GB and smaller) are refused with an error code.
- Writing: multi-sector write (`CMD25`), token `0xFC` per sector, stop token
  `0xFD`. Stay inside one multi-sector write while data keeps coming; close it
  after `SD_BURST_SECTORS` sectors or when the source has been empty for a
  timeout, then open the next. Single-sector writes are too slow for
  568 kB/s on many cards.
- The stream is packed densely: byte `p` of a session's data is stream offset
  `sess_s0_off + p`. Records cross sector boundaries.
- Session header sector (512 bytes): ASCII `HDEMGSD1`, then u32 version = 1,
  session count since reset, `s0_off`, `tick`, `unix_s`, this sector's number;
  zeros; zlib CRC-32 of bytes 0–507 in bytes 508–511.
- Raw card, no file system. `next_sector` starts at 2,048 after reset.

### 5.6 `sens_reader` (desktop)

```systemverilog
module sens_reader #(
    parameter int CLK_HZ   = 96_000_000,
    parameter int SCLK_DIV = 48            // bus clock = clk / (2*DIV): 1 MHz
) (
    input  wire        clk,
    input  wire        rst_n,
    output wire        sens_sclk,
    output wire        sens_mosi,
    output wire        imu_cs_n,
    output wire        mag_cs_n,
    input  wire        imu_miso,
    input  wire        mag_miso,
    input  wire        imu_int1,           // asynchronous
    input  wire        mag_int,            // asynchronous
    output wire        imu_sync_o,         // the IMU's FSYNC pin: driven low unless told otherwise
    output wire        imu_sync_oe,
    input  wire        imu_en,
    input  wire        mag_en,
    input  wire        init_go,            // strobe: run the set-up list for the enabled devices
    input  wire [31:0] imu_period,         // ticks between reads; 0 = read on the interrupt line
    input  wire [31:0] mag_period,
    input  wire [31:0] tick,
    input  wire        pt_go,              // host pass-through: one register access
    input  wire        pt_dev,             // 0 IMU, 1 magnetometer
    input  wire        pt_read,
    input  wire [7:0]  pt_reg,
    input  wire [7:0]  pt_wdata,
    output wire        pt_busy,
    output wire [7:0]  pt_rdata,
    output wire        s_req,              // record source, section 4.2 (source 1)
    output wire [7:0]  s_type,             // 3
    output wire [7:0]  s_flags,            // 0
    output wire [15:0] s_nch,              // device: 0 IMU, 1 magnetometer
    output wire [31:0] s_tcap,
    output wire [8:0]  s_plen,
    input  wire        s_gnt,
    output wire        s_valid,
    input  wire        s_ready,
    output wire [7:0]  s_data,
    output wire [7:0]  imu_id,             // identity bytes read during set-up
    output wire [7:0]  mag_id,
    output wire        init_done,
    output wire [31:0] imu_count,
    output wire [31:0] mag_count,
    output wire [31:0] overruns            // a reading was ready while the last was still waiting
);
```

- A scripted bus engine, not chip-specific logic. Per device: a set-up list of
  register writes and one read descriptor (start register, byte count), kept
  in one include file (`sens_script.svh`) so values can be corrected from the
  datasheets without touching the logic.
- The pass-through lets the host read and write any sensor register over the
  debug UART, so the set-up list can be found on the bench.
- Both chips share the clock and data-out pins, with separate chip selects and
  data-in pins. A reading is one burst; the two devices never overlap.

### 5.7 `backchan_rx`, `stream_ctrl`

Section 8 for the messages. `stream_ctrl` keeps one backfill range
`[bf_from, bf_to)`: a live drop starts or extends it; a range request replaces
or queues behind it; reader A works through it. It starts and stops reader B
for the card (`sd_mode`: 0 off, 1 record everything, 2 spill when
`esp_ready` has been low or the link reported down for longer than
`spill_ticks`). It produces TIME records on a time message and STATUS records
every `status_period` ticks (0 = never).

---

## 6. Board top and port select

- `conn_sel[k]` high selects port k (A = 0). The lowest-numbered switch that is
  on wins; none on means port A. A register can override the switch.
- Unselected ports idle: chip select high, clock low, data low.
- Core `miso0` = the selected port's `MISO1`, `miso1` = its `MISO2`.
- LVDS outputs and inputs through pad flip-flops (`IOB = "TRUE"`), one set per
  port; the 100 Ω input termination is already in the generated XDC.
- `WITH_EMU = 1` builds the on-chip emulated headstages, reached with `MODE`
  bit3 as on the Arty; the LVDS outputs then stay idle.
- `imu_sync` is driven low. `gpio[25:0]` and `sdio_d[3:1]` are never driven.
- LEDs: `led[0]` running, `led[1]` a transfer went to the ESP (stretched),
  `led[2]` headstage link check passing.

---

## 7. Registers

The text protocol and addresses `00`–`2B` of `CONTRACTS.md` section 4 are
unchanged. `ctrl_regs` gains a small extension bus so addresses `40`–`7F` are
answered by `rev1_regs`; on the Arty builds the bus is tied off and those
addresses still answer `err`. `ID` reads `0x1C10_0003` on Rev1.

The Rev1 map is owned by the Mac session and lives in `rev1_regs.sv` and
`docs/rev1/REGISTERS.md` once written. Modules take settings and give status
as plain ports; they do not decode addresses.

---

## 8. What the FPGA expects from the ESP later

Recorded here so firmware can follow; **no firmware is written in this effort**
and every item below is off by default.

- **Transfers** are a whole number of records, 28 to 1,420 bytes, length
  varying unless `xfer_fixed` is set.
- **Back channel**: a UART from the ESP on `sdio_d[1]`, 115,200 baud 8N1, idle
  high. Frame: `0xC3`, type, length, payload, CRC-16/CCITT-FALSE (low byte
  first) over type, length and payload.

| Type | Payload | Effect |
|---|---|---|
| `01` ACK | `off` u32 | everything below this offset has reached the PC |
| `02` RANGE | `from` u32, `to` u32 | backfill these offsets from the PSRAM |
| `03` TIME | `unix_s` u32, `ms` u16 | wall-clock time now; the FPGA emits a TIME record |
| `04` LINK | `state` u8 | 0 = wireless down, 1 = up |

- **Link level**: `sdio_d[2]` high = wireless up, as a faster alternative to the
  LINK message. `sdio_d[3]` is spare.
- Which ESP pins those three nets reach, and whether any is a boot-strap pin,
  has not been confirmed from the schematic. The FPGA only ever listens on
  them.

---

## 9. Changes to existing files

Kept as small as possible so the Arty builds are bit-for-bit what they were.

| File | Change | Default keeps old behaviour? |
|---|---|---|
| `fpga/rtl/rx/spi_master.sv` | parameter `CS_HOLD` (ticks from the last clock edge to chip select rising). Rev1 uses 2: the review's fix H1, which gives module B's last bit the same two ticks as every other bit | yes, 1 |
| `fpga/rtl/rx/ctrl_regs.sv` | extension bus for `40`–`7F`; parameters `ID_VALUE` and `SPI_DIV_RESET` (Rev1: 1, because `SPI_DIV` 0 runs the converters 9 % faster than the chip allows, review item M1) | yes |
| `fpga/rtl/rx/rx_top.sv` | tie off the extension bus | yes |
| `fpga/sim/run_sim.sh` | call `fpga/sim/run_rev1_sim.sh` at the end | adds tests only |
| `CONTRACTS.md` | not changed. Rev1's wire format is this file | — |

---

## 10. Rules for all RTL and testbenches

- SystemVerilog that Icarus 13 (`iverilog -g2012`) and Vivado both accept. No
  interfaces, structs, packages, classes or unpacked array ports. Flatten
  vectors. `` `default_nettype none `` at the top of every file, restored to
  `wire` at the bottom.
- Synchronous active-low reset. No latches. No `initial` in synthesised code
  except memory contents. Memories written so Vivado infers block RAM
  (registered read, as `dgram_mem.sv`).
- No vendor cells outside `fpga/boards/`. `rev1_core` and everything under it
  must simulate without `unisim_stubs.sv`.
- Every module has a self-checking testbench that prints `ALL CHECKS PASSED`
  only when every check ran and passed, and exits non-zero otherwise.
- **A test must be able to fail.** For each testbench, break the design in one
  place on purpose, confirm the test fails, restore it, and say so in the
  status file. A check that cannot fail does not count (see review items
  M17–M19 for what that looks like).
- One manifest per testbench in `fpga/sim/rev1/<name>.f`: line 1 the top module
  name, then one source file per line, optional last line
  `post: <command>` for a Python check. `run_rev1_sim.sh` runs them all. Each
  session adds only its own manifests, so there is nothing to merge.
- Simulation models of outside parts go in `fpga/sim/models/` and must
  **complain** about protocol breaches (timing, order, illegal commands), not
  quietly tolerate them.
- Python for checks is standard library only (CI has no numpy).
- Comment the way the existing files do: a header that says what the module is
  for and why it is shaped that way.

---

## 11. Not yet checked against a datasheet

These came from the layout owner's notes or from memory. Each is a parameter
or a table entry so it can be corrected in one place.

| Item | Assumed | Source |
|---|---|---|
| PSRAM opcodes (`35h` `F5h` `66h` `99h` `9Fh` `38h` `EBh`), 6 wait clocks on quad read | as listed | memory + layout notes |
| PSRAM chip-select low limit | 4 µs (design uses 3.5) | layout notes |
| PSRAM burst may not cross a 1,024-byte page; none across 8 MB | never cross 1,024 | layout notes |
| PSRAM power-up wait | 150 µs (design waits 200) | layout notes |
| PSRAM read timing at 24 MHz | `rd_phase` found on the bench | — |
| IMU and magnetometer register addresses and set-up values | in `sens_script.svh` | memory |
| IMU FSYNC pin should be low when unused | driven low | memory |
| microSD pull-ups on the unused data lines | assumed on the board | open with the layout owner |
| ESP pins behind `sdio_d[3:1]` | unknown | schematic not traced |

A simulation model written from the same assumption as the design proves the
logic, not the assumption. Say so wherever it applies.
