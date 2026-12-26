# Rev1 FPGA design

The contract for the Rev1 board's FPGA code. `HANDOFF.md` says who does what;
`PLAN.md` lists the work packages. This file says what gets built and how the
pieces meet. **The Mac session owns this file.** Propose changes in your status
file; do not edit it from the desktop session.

Scope: SystemVerilog for the Spartan-7 (XC7S50-2CSGA324I), its testbenches,
simulation models and the Python used to check simulations. **Nothing under
`esp/` or `host/` is changed.** Where the ESP32 or the PC would have to change
later, this file only records what the FPGA expects of them.

Revised on 26 December after the new schematic (`BOARD.md`: a second PSRAM
chip and one new pin) and after each chip's datasheet was read
(`datasheets/`). Section 11 lists what that settled and what is still open.

---

## 1. What the board has, and what the design must do

| Interface | Pins (HDL ports, `fpga/boards/hdemg_rev1_pins.xdc`) | Use |
|---|---|---|
| 4 headstage ports A–D, LVDS | `afe_{csn,sclk,mosi,miso1,miso2}_{p,n}[3:0]` | One port active at a time: 2 × RHD2164 = 128 channels |
| Port select DIP switch | `conn_sel[3:0]`, high = on | Picks the active port |
| ESP32-C5 link | `qspi_sclk`, `qspi_cs_n`, `qspi_dq[3:0]`, `esp_ready` | Records out, as today (SPI slave HD, FPGA is master) |
| Spare ESP lines | `sdio_d[3:1]` | ESP → FPGA back channel (section 8). Inputs only |
| PSRAM, 2 × 16 MB | `buf_clk`, `buf_cs_n[1:0]`, `buf_io[3:0]` | Ring buffer: every record is written here |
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
| `spi_master` etc. | `fpga/rtl/rx/` (existing) | Mac | Reused. New parameters whose defaults keep the old behaviour (section 9) |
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
| 4 | 4 | `seq` | counter per class: RAW16 and COMPRESSED share the frame counter; SENSOR has one per device; TIME and STATUS have one each |
| 8 | 4 | `t_cap` | 96 MHz tick when the data was captured |
| 12 | 4 | `t_tx` | 96 MHz tick when the record entered a transfer to the ESP. **Zero in the PSRAM and on the card. Not covered by the checksum** |
| 16 | 2 | `n_ch` | EMG: channel count (128). SENSOR: device (0 IMU, 1 magnetometer). Others: 0 |
| 18 | 2 | `payload_len` | real payload bytes, 0–256 |
| 20 | 4 | `offset` | stream offset of this record's byte 0, mod 2^32 |
| 24 | P | payload | `payload_len` bytes, then zeros up to a multiple of 4. P is `payload_len` rounded up to a multiple of 4 |
| 24+P | 4 | `crc32` | zlib CRC-32 of bytes 0 … 24+P−1, with `t_tx` taken as zero |

- Bytes 0–19 are the version-2 frame header of `CONTRACTS.md` section 1,
  unchanged. `offset` and `crc32` are new.
- Total length `L = 28 + P`, always a multiple of 4. A 128-channel RAW16 record
  is **284 bytes**. No record is longer.
- **Stream offset.** A 32-bit count of every byte of every record since reset.
  A record's PSRAM address is its offset mod the ring size (2^25 with both
  chips, section 5.3), so "resend from offset X" needs no table. It is also how the PC spots gaps and
  duplicates.
- CRC-32 is the zlib one (reflected 0xEDB88320, init and final XOR all ones) so
  `zlib.crc32` checks it. Because `t_tx` is zero when the checksum is computed
  and is only filled in as the record leaves for the ESP, the link never
  recomputes a checksum.
- **A sample the FPGA itself drops leaves no gap in `seq`.** `rec_mux` numbers
  the records it is given, so a sample lost to `emg_overruns` shows as a jump
  in `t_cap` and in the `emg_overruns` field of STATUS, not in `seq`. This is
  on purpose: a gap in `seq` means "a record was lost on the way", and the
  decoder then has to wait for the next keyframe. A dropped sample never
  entered the codec, so the decoder is still in step and must not wait.
- Payload limits (256 bytes; 252 for COMPRESSED) are kept by the module that
  produces the payload. `rec_mux` does not check them.
- `flags` bit 1 is set on **every** EMG record while the codec is on, RAW16
  ones included. That is how a decoder tells a raw fallback (the codec state
  moves on) from plain raw data.

Payloads:

| Type | Payload |
|---|---|
| RAW16 | `n_ch` × int16, channel order of `CONTRACTS.md` section 1 |
| COMPRESSED | Codec bitstream for one sample, at most 252 bytes (`docs/rev1/CODEC.md`, written by work package C1). A sample that does not shrink is sent RAW16 |
| SENSOR | The bytes read from the device, in bus order, which is **high byte first** within each value (unlike the rest of the record). IMU: 14 bytes (temperature, accelerometer X Y Z, gyroscope X Y Z, each 16-bit signed). Magnetometer: 7 bytes (the top 16 bits of X, Y, Z, then one byte holding the low 2 bits of each; unsigned). `t_cap` is the tick of the data-ready edge |
| TIME | `unix_s` u32, `ms` u16, 0 u16, `emg_seq` u32 (the frame counter when the time message arrived). `t_cap` = tick of arrival |
| STATUS | `ack_off`, `oldest_off`, `live_drops`, `ring_drops`, `backfill_lost`, `sd_sector`, `state`, `emg_overruns`: eight u32, all sampled in the same clock. `ack_off` is the last ACK accepted, as sent. The bits of `state` are listed in `REGISTERS.md` and `briefs/M6B.md` section 3.7 |

KEYFRAME: the codec's state is reset before a keyframe and the keyframe itself
is always RAW16, so a decoder that lost records can start again at the next one.
`docs/rev1/CODEC.md` is the bit-exact definition and wins over anything said
about the codec here.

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
| `s_type[7:0]`, `s_flags[7:0]`, `s_nch[15:0]`, `s_tcap[31:0]`, `s_plen[8:0]` | out | header fields. Stable from `s_req` until the last payload byte is taken (with `s_plen` = 0: until `s_gnt`) |
| `s_gnt` | in | one clock: this record is starting |
| `s_valid`, `s_data[7:0]` | out | payload bytes, exactly `s_plen` of them, in order. `s_valid` may already be high before `s_gnt`; no byte is taken before it |
| `s_ready` | in | `rec_mux` takes the byte this clock (`valid && ready`) |

`rec_mux` writes the header (assigning `seq` and `offset`, `t_tx` = 0), the
payload, the zero padding and the CRC. `s_plen` = 0 is legal.

- **A source has its whole payload ready before it raises `s_req`** and then
  gives the bytes without waiting for anything outside itself (a clock or two
  between bytes for a memory read is fine). `rec_mux` tolerates a pause, but
  every other source, the EMG included, waits behind it.
- A source must be able to wait. One record takes `rec_mux` at most about 300
  clocks, and a low-priority source can wait for several records.
- `rec_mux` gives out `emg_seq[31:0]`, the `seq` the next EMG record will
  get, for the TIME payload. `seq_clr` (a strobe) zeroes the sequence
  counters; only reset zeroes the stream offset.

### 4.3 Pull record stream (`ring_rd` → `link_tx`, `ring_rd` → card)

`valid`, `ready`, `data[7:0]`, plus `sop`, `eop` and `len[10:0]` as in 4.1.
A byte moves when `valid && ready`. The card side ignores `sop`/`eop`/`len`.

### 4.4 PSRAM bus port (`ring_arb` → `psram_qpi`)

| Signal | Meaning |
|---|---|
| `init_done` | start-up has been tried on every chip; requests are honoured |
| `chip_ok[1:0]` | per chip: its identity check passed. Stable once `init_done` is high |
| `req`, `we`, `chip`, `addr[CHIP_AW-1:0]`, `len[6:0]` | one burst of `len` bytes (1–`BURST_MAX`) on chip `chip`. Held until `gnt` |
| `gnt` | one clock: burst accepted |
| `wdata[7:0]`, `wpop` | write: the engine takes `wdata` when it pulses `wpop`; the next byte must be there the clock after |
| `rdata[7:0]`, `rvalid` | read: `len` bytes in order |
| `done` | one clock: chip select has been high for a full bus-clock period and the next burst may be granted |

Rules the requester keeps: a burst never crosses a 1024-byte boundary
(`addr[9:0] + len ≤ 1024`), and never names a chip whose `chip_ok` is low.
Rules the engine keeps: chip select low no longer than `TCEM_CLKS`, and never
both chip selects low. The simulation model treats a breach of any of these as
an error. The page rule is not a formality: the part wraps to the start of the
same page without any sign, so a breach silently damages data.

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
  is enabled or counters are cleared. The keyframe sets the state from its
  own sample and is not itself predicted.
- The codec's state advances on every later frame while enabled, whatever the
  frame was sent as.
- Budget: codec pass at most 8 clocks per channel (1,024 clocks per sample).
  The shortest sample period on Rev1 is 5,882 clocks (16.3 kS/s, `SPI_DIV` 1).
- A sample that completes while the previous one is still waiting for
  `rec_mux` is dropped and counted (`emg_overruns`). A dropped sample never
  enters the codec and does not count towards `key_interval`.
- Codec enable, `key_interval` and a clear of the counters take effect
  between samples, never while one is being coded or sent.
- Bit-exact with `tools/rev1/codec_ref.py`, proven on the committed vectors in
  `fpga/sim/vectors/rev1/`, **including the codec state at the end**: a state
  field one bit too narrow gives the right payloads on every vector and shows
  only in the state.
- The codec (work package C1, `CODEC.md`): each channel is predicted from its
  own last value plus none, half, three quarters or all of the previous
  channel's step in the same sample, whichever of the four has had the
  smallest running error; the error is sent as an adaptive Golomb-Rice code.
  No multiplier, 120 bits of state per channel. Measured on the four public
  data sets with a keyframe every 256 samples: payload 1.31 to 1.99 times
  smaller, mean 1.63; counting the 28 bytes every record carries, mean 1.52.

### 5.2 `psram_qpi`

Checked against the ISSI datasheet. `datasheets/psram.md` has the transfers
clock by clock and every number below with its page.

- Parameters: `NCHIP` = 2, `CHIP_AW` = 24 (address bits per chip),
  `BURST_MAX` = 32, `TCEM_CLKS` = 336 (3.5 µs; the part's limit is 4 µs),
  `ID0_A` = `9Dh`, `ID0_B` = `0Dh`, `ID1` = `5Dh`, every opcode, and the
  waits and the number of tries (`WAIT_PU_CLKS`, `WAIT_RST_CLKS`, `TRIES`,
  `CSH_CLKS`) so a testbench can shorten them. The exact port list is in
  `briefs/M3.md`.
- Idle: clock low, every chip select high, data lines not driven. The
  burst-length command `C0h` is never sent (it is a toggle).
- Start-up, always at 24 MHz, for chip 0 and then chip 1:
  1. wait 200 µs after reset (the part needs 150 µs from power-up), then give
     one clock pulse with chip select high;
  2. exit-quad `F5h` on four lines (2 clocks), in case the chip is still in
     quad mode from before a reconfiguration;
  3. reset-enable `66h`, then reset `99h`, each 8 clocks on `dq[0]` only and
     with nothing between them; wait 200 µs;
  4. read ID: `9Fh`, 24 address clocks, then **3 bytes** in on `dq[1]`
     (56 clocks; all 8 ID bytes would hold chip select low too long);
  5. the chip is good if byte 0 is `ID0_A` or `ID0_B` and byte 1 is `ID1`.
     Otherwise repeat from step 2, 4 tries in all, then leave `chip_ok` low;
  6. enter-quad `35h` on `dq[0]`, good chips only.

  Chip select is high for at least one bus-clock period after every command.
  `init_done` rises when every chip has been tried. The three ID bytes of each
  chip come out on `chip_id[24*NCHIP-1:0]` (chip k in bits `24k+23 : 24k`,
  byte 0 lowest) and go to a status register.

  There is one `dq_oe` for all four lines, so the one-line commands also
  drive `dq[3:1]` while the command and address go out. That is harmless: the
  chip does not drive or read those lines then. The lines are released for
  the ID bytes. Start-up therefore never exercises `dq[2]` and `dq[3]`; the
  ring's line test (section 5.3) does.
- Bursts in quad mode, high nibble first, `dq[3]` the top bit of each nibble,
  outputs changing on the falling bus-clock edge: write `38h` + 24-bit address
  + data (8 + 2·`len` clocks); read `EBh` + address + 6 wait clocks with the
  lines released + data (14 + 2·`len` clocks). Address bits above `CHIP_AW`
  are sent as zero.
- `fast` (input from a register, default 0): bus clock 24 MHz when 0, 48 MHz
  when 1. Nothing slower is offered: at 16 MHz a 32-byte burst would hold chip
  select low for longer than the part allows.
- `rd_phase[3:0]`: the core samples `dq_in` that many 96 MHz clocks after the
  clock in which it drove the bus clock high. The board top puts one flip-flop
  on every output and one on every input, which costs two clocks, so the
  default is **3**: two for the pads and one more to sit in the middle of the
  data window. By the datasheet numbers 3 is right at 24 MHz and the first
  thing to try at 48 MHz. Chip select stays low until the last nibble has been
  sampled. Testbenches put the same two flip-flops between core and model.
  **The register behind `rd_phase` resets to 3**: start-up reads the chip ID
  with it before any host can write a register, and a wrong value makes good
  chips look absent.
- Pins: `sclk`, `cs_n[NCHIP-1:0]`, `dq_out[3:0]`, `dq_oe`, `dq_in[3:0]`.
- The simulation model (`fpga/sim/models/psram_model.sv`, one instance per
  chip) starts in one-line mode and follows the mode commands; wraps inside
  the 1,024-byte page as the part does **and reports it as an error**; reports
  chip select low for more than 4 µs or high for less than one clock period,
  and a transfer while its neighbour is also selected; drives read data as
  unknown from 1.5 ns to 7 ns after each falling clock edge and releases the
  lines when chip select rises, so a wrong sampling point fails the test; and
  can be told to start in quad mode, to answer with the substitute part's ID,
  or to be absent.

### 5.3 `ring_wr`, `ring_rd`, `ring_arb`

- Ring size: `2^CHIP_AW` bytes per chip. With both chips good the ring is
  `2^(CHIP_AW+1)` bytes (32 MB on the board) and bit `CHIP_AW` of the ring
  address picks the chip. If only one chip passed its identity check, the
  ring uses that chip alone and is half the size. `ring_chips[1:0]` (the
  chips in use) is taken from `chip_ok` when start-up finishes, can be
  overridden by a register, and only changes while streaming is stopped.
  Testbenches use `CHIP_AW` 11–15 so wrap and overwrite come in milliseconds.
- **The substitute part is half the size.** A chip whose first ID byte is
  `ID0_B` holds 8 MB, not 16. If any chip in use answered `ID0_B`, every chip
  in use is treated as `2^(CHIP_AW-1)` bytes (`ring_half` = 1) and the chip is
  picked by bit `CHIP_AW-1` of the ring address. Without this rule the ring
  would address the small part past its end and damage its own data with no
  sign.
- **Line test before the ring is used.** Once `init_done` is high, and before
  the first record is written, the ring writes an 8-byte pattern in which all
  four data lines take both levels (`A5 5A 3C C3 0F F0 96 69`) to address 0
  of each good chip and reads it back. A chip that fails is taken out of
  `ring_chips` and reported in `ring_test_fail[1:0]`. Start-up alone cannot
  see a broken `dq[2]` or `dq[3]`, because the ID read uses one line.
- `ring_wr`: push stream in, whole-record admission into a 2,048-byte FIFO,
  written in bursts to `addr = offset mod ring size`. Publishes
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
- `ring_top.stopped` (the only time the choice of chips may change) is
  driven by `rev1_core`: sampling not running, streaming off, and both
  sensors off.
- **What the ring can carry** (measured in `tb_rev1_ring_rate`, 284-byte
  records): the writer alone 10.3 MB/s at 24 MHz and 20.2 MB/s at 48 MHz;
  the writer with both readers keeping up 3.26 MB/s at 24 MHz and 6.33 MB/s
  at 48 MHz. See "Which rates fit" in section 11.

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
  = 8 MHz, the bench-proven speed). One transfer is therefore **two**
  chip-select pulses, the data and then `WR_DONE`; the data lines stay driven
  in the gap between the two, and are driven for at least one bus-clock
  period before chip select first falls.
- `xfer_fixed` (register bit, default 0): pad every transfer with zero bytes to
  `MAX_XFER`, for firmware that wants one length.
- `link_en` input: when low (ESP says wireless is down) nothing is sent; live
  records then drop and are backfilled later.
- While `enable` is low `link_tx` refuses every live record and reports each
  as a drop. `rev1_core` therefore passes the drop report to `stream_ctrl`
  only while streaming is enabled; otherwise the first enable would backfill
  everything still in the ring.
- **A backfill record already taken from the ring reader is never thrown
  away.** There is no drop report for backfill, so when `link_en` or `enable`
  falls with a backfill record inside `link_tx`, it is kept and sent when the
  link is up again. (`stream_ctrl` counts on this.)
- Data-line drive (`dq_oe`): the four data lines are driven during a
  transfer, and held low between transfers while `esp_ready` is high. When
  `esp_ready` is low and no transfer is running they are released:
  `qspi_dq[1]` reaches one of the module's boot-strap pins (IO2), and a low
  ready line is how a module in reset or booting looks. Clock (low) and chip
  select (high) are always driven.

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
    output wire        imu_sync_o,         // the IMU's pin 9: low, or a 32 kHz clock (imu_clkin_en)
    output wire        imu_sync_oe,        // low until the set-up list has made pin 9 an input of the chip
    input  wire        imu_en,
    input  wire        mag_en,
    input  wire        imu_clkin_en,       // 1: 32 kHz on pin 9 and the external-clock set-up entries
    input  wire        init_go,            // strobe: run the set-up list for the enabled devices
    input  wire [31:0] imu_period,         // ticks between reads; 0 = read on the interrupt line
    input  wire [31:0] mag_period,
    input  wire [31:0] wd_ticks,           // interrupt mode: read anyway after this long with no edge; 0 = off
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
    output wire        imu_id_ok,          // the identity byte was the expected one
    output wire        mag_id_ok,
    output wire        init_done,
    output wire [31:0] imu_count,
    output wire [31:0] mag_count,
    output wire [31:0] overruns,           // a reading was ready while the last was still waiting
    output wire [31:0] timeouts            // reads started by the watchdog, not by an interrupt
);
```

Checked against both datasheets: `datasheets/imu.md` and `datasheets/mag.md`
hold the register lists with every value and its page ("Proposed start-up
list", "Sample read", "Per-sample sequence").

- A scripted bus engine, not chip-specific logic. The script is one include
  file (`sens_script.svh`), so values can be corrected without touching the
  logic. Per device it holds: a set-up list whose entries are *wait* (a time),
  *write* (register, value) or *read and compare* (register, expected value,
  which sets `*_id_ok`); the sample read (first register, byte count); and a
  list of writes to send after every sample read (may be empty).
- Bus: SPI mode 3 (the clock idles high, data is sampled on the rising edge),
  most significant bit first; the first byte is the read flag in bit 7 and
  then the address. **`sens_mosi` changes only while `sens_sclk` is low:**
  never while it is high, and never while idle. The shared clock and data
  lines are also both chips' I²C pins, and a chip whose select is high could
  take a data edge during clock-high for an I²C start. The chip models report
  such an edge as an error.
- The IMU's I²C is switched off in the set-up (`4Ch` = `33h`) **even when only
  the magnetometer is enabled**, and the IMU's bank register is written to 0
  before anything else. The magnetometer has no such switch, hence the rule
  above.
- The two interrupt lines are ignored until set-up has finished (before then
  one floats and the other has the wrong polarity; the pin file gives both a
  pull-down). After that a rising edge starts a sample read and its tick is
  `t_cap`. The magnetometer's interrupt has to be cleared after every read
  (write `08h` = `01h`): that is its after-read list.
- Watchdog: in interrupt mode, when no edge has come for `wd_ticks`, read
  anyway and count it in `timeouts`, so one lost interrupt cannot stop a
  device for good.
- `imu_clkin_en` high: `imu_sync_o` carries a 32 kHz square wave (96 MHz /
  3,000) and the set-up list includes the external-clock entries, which ties
  the IMU's sample rate to the EMG clock. Low (the default): the pin is
  driven low. Either way `imu_sync_oe` stays low until the set-up list has
  written the register that makes pin 9 an input of the chip (`7Bh` in bank
  1): after power-up the pin is the chip's INT2 **output**, and driving it
  then would put two outputs on one net. The clock option is the last thing
  to build.
- The pass-through lets the host read and write any sensor register over the
  debug UART, so the lists can be corrected on the bench. Bit 7 of `pt_reg` is
  ignored. The magnetometer's control registers cannot be read back.
- Both chips share the clock and data-out pins, with separate chip selects and
  data-in pins. A reading is one burst; the two devices never overlap.
  Payloads: IMU 14 bytes from `1Dh`, magnetometer 7 bytes from `00h`.

### 5.7 `backchan_rx`, `stream_ctrl`

Section 8 for the messages. `stream_ctrl` keeps one backfill range
`[bf_from, bf_to)`: a live drop starts or extends it; a range request becomes
the range when none is pending and otherwise waits in a one-deep queue;
reader A works through it. It starts and stops reader B
for the card (`sd_mode`: 0 off, 1 record everything, 2 spill when
`esp_ready` has been low or the link reported down for longer than
`spill_ticks`). It produces TIME records on a time message and STATUS records
every `status_period` ticks (0 = never).

Built in work package M6B; `briefs/M6B.md` has the exact rules. Three that
reach outside the module:

- **Offsets are compared as signed differences, which only works within
  2^31 bytes.** At 568 kB/s the stream passes that in 63 minutes, so every
  stored offset (the range, the queue, the last ACK) is moved along with
  `oldest_off` as the ring advances.
- **The card path needs a drain.** When a card session dies in mid-record,
  the card writer never takes the rest of the record reader B is sending and
  the reader would stay busy for ever. `stream_ctrl` gives `sd_drain`;
  `rev1_core` wires `rdb_ready = d_ready || sd_drain` and
  `d_valid = rdb_valid && !sd_drain`.
- Card order: `sess_start`, wait for `sess_open`, then start reader B; to
  close, stop reader B, wait for its `done`, then `sess_stop`.
- "Byte `p` of a session is stream offset `sess_s0_off + p`" (section 5.5)
  holds only until a reader skips; after a skip the card image has a jump,
  which the records' own `offset` fields show.

---

## 6. Board top and port select

- `conn_sel[k]` high selects port k (A = 0). The lowest-numbered switch that is
  on wins; none on means port A. A register can override the switch. On the
  board each line has a 10 k pull-down and the switch closes to 3.3 V
  (`BOARD.md`), so an open switch reads low and nothing floats.
- The selection takes effect only while the core's chip select is high.
  Moving the switch while sampling can still put two ports into one sample
  and nothing marks it: change ports only while stopped.
- Unselected ports idle: chip select high, clock low, data low.
- Core `miso0` = the selected port's `MISO1`, `miso1` = its `MISO2`.
- LVDS outputs and inputs through pad flip-flops (`IOB = "TRUE"`), one set per
  port; the 100 Ω input termination is already in the generated XDC.
- `WITH_EMU = 1` builds the on-chip emulated headstages, reached with `MODE`
  bit3 as on the Arty; the LVDS outputs then stay idle.
- `imu_sync` goes through a tri-state pad (`I = imu_sync_o`,
  `T = ~imu_sync_oe`) and is released after reset; `sens_reader` drives it
  only once its set-up has made the IMU's pin 9 an input (section 5.6).
  `gpio[25:0]` and `sdio_d[3:1]` are never driven.
- `buf_cs_n[1:0]`: one chip select per PSRAM chip. Every PSRAM, ESP, card and
  sensor pad has one flip-flop in each direction.
- **Pad flip-flops, exactly** (the desktop's build refuses anything else):
  each pad has its own flop with `IOB = "TRUE"` and nothing between the flop
  and the buffer; `buf_io` and `qspi_dq` have one output-enable flop **per
  bit**; where the core needs to read back what a pad flop drives, it reads a
  second copy of the flop, not the pad flop. Outputs: `afe_*` (through the
  LVDS buffers), `qspi_sclk`, `qspi_cs_n`, `qspi_dq`, `buf_clk`, `buf_cs_n`,
  `buf_io`, `sd_clk`, `sd_cmd`, `sd_dat[3]`, `sens_sclk`, `sens_mosi`,
  `imu_cs_n`, `mag_cs_n`. Inputs: the headstage data lines, `buf_io`,
  `sd_dat[0]`, `imu_miso`, `mag_miso`.
- An input pad flop makes an asynchronous input reach a module's own two-flop
  synchroniser one clock later. Harmless, but count it.
- **Reset, and the one asynchronous reset in Rev1.** The button resets the
  MMCM, so the clock stops while it is held. A pad flop with a synchronous
  reset would then freeze in whatever state it was in: a chip select held
  low, or the ESP data lines driven into a module that is rebooting. So the
  **output** pad flops (and the lamps) are cleared asynchronously and
  released in step with the clock; everything else keeps the synchronous
  reset of section 10. Every output pad flop resets, and powers up, to its
  idle level: chip selects high, clocks low except `sens_sclk` high,
  tri-state lines released.
- Pulls set in the generated pin file: pull-down on `esp_ready`, `imu_int1`
  and `mag_int`; pull-up on `buf_io[1:0]` (the board pulls up only
  `buf_io[3:2]`), so a missing PSRAM chip reads as all ones.
- `sd_cd_n` is taken as low = card present; a register bit inverts it,
  because the schematic does not show which way the socket's switch works.
- The card's command and chip-select pins stay released until the card is
  enabled by its register; `sd_dat[2:1]` are never driven, `sd_dat[0]` is an
  input.
- Asynchronous inputs are synchronised in the module that uses them. One
  exception: `esp_ready` has two synchronisers, one inside `link_tx` and one
  in `rev1_core` for `stream_ctrl`. No decision uses both copies.
- LEDs, as labelled on the schematic. `led[0]` "Receiver Running": lit while
  sampling runs, blinking at 4 Hz if the headstage link check is failing
  (steady in pattern mode, where no link check runs).
  `led[1]` "FPGA Heartbeat": blinks at 1 Hz whenever the clock is locked.
  `led[2]` "QSPI Active": a stretched pulse for each transfer to the ESP.

---

## 7. Registers

The text protocol and addresses `00`–`2B` of `CONTRACTS.md` section 4 are
unchanged. `ctrl_regs` gains a small extension bus so addresses `40`–`7F` are
answered by `rev1_regs`; on the Arty builds the bus is tied off and those
addresses still answer `err`. `ID` reads `0x1C10_0003` on Rev1.

The extension bus (built in work package M1A; `briefs/M1A.md` section 3.2 has
the full table). It is used only when `ctrl_regs` has `EXT_EN` = 1:

| Signal | Dir (`ctrl_regs` side) | Meaning |
|---|---|---|
| `ext_wr` | out | one clock: write `ext_wdata` to `ext_addr` |
| `ext_rd` | out | one clock: read `ext_addr` |
| `ext_addr[7:0]` | out | valid with the strobe, always `40`–`7F` |
| `ext_wdata[31:0]` | out | valid with `ext_wr` |
| `ext_ack` | in | 1 = that address exists and the access was accepted |
| `ext_rdata[31:0]` | in | the value read |

**The answer is registered.** The responder sees the strobe on one clock edge
and must present `ext_ack` and `ext_rdata` from flip-flops so that they are
valid at the next edge, where `ctrl_regs` samples them; there is no wait
state. A responder that answers in the same clock as the strobe reads as an
error. `ext_ack` = 0 gives the same `err` answer as an unknown address:
`rev1_regs` answers 0 for addresses it does not have and for writes to
read-only addresses.

Some version-2 registers keep their address but mean something slightly
different on Rev1, because the blocks they counted are gone (`briefs/M7B.md`
has the exact list): `FRAMES` is the EMG sequence counter, `DGRAMS` the
transfers finished, `FIFO_HIGH` reads 0, `OVERRUNS` is missed sample starts
plus `emg_overruns`, `STALLS` counts clocks with data waiting and the ESP not
ready, `CAPS` shows the live link divider, and `MODE` bit 1 has no effect.

The Rev1 map is owned by the Mac session and lives in `rev1_regs.sv` and
`docs/rev1/REGISTERS.md`. Modules take settings and give status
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
| `01` ACK | `off` u32 | everything below this offset has reached the PC. Must be a record boundary. An ACK beyond what has been written is ignored and counted |
| `02` RANGE | `from` u32, `to` u32 | backfill these offsets from the PSRAM. `from` must be the offset of a record (an `offset` field the PC has seen, or the end of one): a start inside a record makes the reader skip to its next index entry, up to 64 kB further on |
| `03` TIME | `unix_s` u32, `ms` u16 | wall-clock time now; the FPGA emits a TIME record |
| `04` LINK | `state` u8 | 0 = wireless down, 1 = up |

- **Link level**: `sdio_d[2]` **low** = wireless up, as a faster alternative
  to the LINK message. The line has a pull-up and reads high whenever the
  module is in reset, booting, or running firmware that does not drive it, so
  high has to mean "not up". A register bit inverts it. `sdio_d[3]` is spare.
- The pins behind those nets (`BOARD.md`, `datasheets/esp32c5.md`):
  `sdio_d[1]` is the module's IO7, `sdio_d[2]` IO14, `sdio_d[3]` IO13, each
  with a 10 k pull-up, so an idle UART line reads high as it should. IO13 and
  IO14 are the module's USB pins until firmware releases them. IO7 is a
  boot-strap pin with no effect at default settings. The FPGA only ever
  listens on all three.
- The real-time clock chip is wired to the ESP alone, so the TIME message is
  the only way the FPGA learns the time of day.
- **Host side, for later:** the present bring-up tool stops on Rev1. It
  expects `ID` = `1C100002` (Rev1 reads `1C100003`), and it writes `SPI_DIV`
  0 by default, which Rev1 stores as 1, so its read-back check fails. Neither
  is changed in this effort.

---

## 9. Changes to existing files

Kept as small as possible so the Arty builds are bit-for-bit what they were.

| File | Change | Default keeps old behaviour? |
|---|---|---|
| `fpga/rtl/rx/spi_master.sv` | parameter `CS_HOLD` (ticks from the last clock edge to chip select rising). Rev1 uses 2: the review's fix H1, which gives module B's last bit the same window as every other bit (it does not add a sampling phase: with a worst-case chip and 5 ns of cable each way both modules have one good phase at `SPI_DIV` 1). The datasheet asks for 20.8 ns there; one tick at `SPI_DIV` 1 is 20.83 ns, which pin skew could use up, and two ticks is 41.7 ns. Chip select is then low for ticks 0–65 and high for 66–83 of each 84-tick command, where `CONTRACTS.md` section 6 describes 0–64 | yes, 1 |
| `fpga/rtl/rx/ctrl_regs.sv` | extension bus for `40`–`7F` (section 7), switched on by `EXT_EN`; parameters `ID_VALUE`, `SPI_DIV_RESET` and `SPI_DIV_MIN`. Rev1: minimum 1, and a write below the minimum is stored as the minimum, because `SPI_DIV` 0 gives the converters 875 ns per sample where the chip needs 950 ns (review item M1) and the host's bring-up tool writes 0 unless told otherwise. Rev1 reset value 3: the setting with a clean bench record (no errors in 20,040 sweeps); 1 is within the datasheet but showed errors on the Arty bench with two chips, so it has to be proven on the real board first. 128 channels: up to 16.3 kS/s at 1, 8.1 kS/s at 3 | yes |
| `fpga/rtl/rx/rx_top.sv` | parameters `CS_HOLD`, `ID_VALUE`, `SPI_DIV_RESET`, `SPI_DIV_MIN` passed down; the extension bus tied off (`EXT_EN` = 0) | yes |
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

## 11. What the datasheets settled, and what is still open

**Settled on 26 December** (fact sheets with page numbers in `datasheets/`,
board facts in `BOARD.md`):

| Item | Result |
|---|---|
| PSRAM opcodes and the 6 wait clocks on a quad read | as assumed |
| PSRAM chip-select low limit | 4 µs up to 85 °C, as assumed; the design uses 3.5 µs. Consequence: only 24 and 48 MHz are offered, and the ID read is 3 bytes |
| PSRAM page rule | 1,024 bytes, and stricter than assumed: the part wraps inside the page silently at any speed. It also covers the boundary between the two dies inside each chip |
| PSRAM power-up wait | 150 µs; the design waits 200 |
| PSRAM read timing | sampling point worked out from the datasheet for 24 MHz (`rd_phase` 3 on the board) |
| IMU and magnetometer registers | start-up lists written from the datasheets; the buses need SPI mode 3 and the data-line rule of section 5.6 |
| IMU pin 9 | after power-up it is an output of the chip (INT2), so the FPGA releases it until set-up has made it an input, then drives it low. It can also take a 32 kHz clock |
| microSD pull-ups | present on every card line |
| ESP pins behind `sdio_d[3:1]` | IO7, IO14, IO13, each pulled up |
| Headstage chip-select hold and conversion time | 20.8 ns and 950 ns: `CS_HOLD` 2 and `SPI_DIV` ≥ 1 are right |
| Port-select switch | closes to 3.3 V, 10 k pull-down on each line: high = on, nothing floats |
| Codec | defined and measured (`CODEC.md`): mean payload ratio 1.63 on the four public data sets, no multiplier |

**Still open.** Each is a parameter, a register or a table entry, so it can be
corrected in one place.

| Item | Where it stands |
|---|---|
| Everything in `BOARD.md` | read from the schematic PDF; the desktop session confirms it in Altium (package DA) |
| PSRAM read sampling point at 48 MHz | **closes on paper at `rd_phase` 3 and only there** (`reports/pads.md`, from the routed board: 8.5 ns on one side, 2.9 ns on the other, before trace delay); 3 is also right at 24 MHz. To be proven on the board. A sweep at room temperature will probably pass at 2 as well, which misses by 1.9 ns in the worst case: keep 3 |
| PSRAM wait after a software reset | the datasheet gives none; 200 µs used |
| IMU datasheet revision | the 2020 revision (1.2) was read; compare the register list with the current one before power-on |
| Sensors: address auto-increment over SPI, and whether a burst read is one coherent sample | neither datasheet says so in words; compare a burst with single reads on the bench |
| Magnetometer at 200 Hz | the datasheet contradicts itself on the bandwidth setting; measure the real rate |
| Magnetometer interrupt | not stated whether it falls by itself; the clear is always sent and the watchdog covers a miss |
| Card-detect switch | assumed closed to ground with a card in; register bit |
| ESP boot-strap pin IO2 (`qspi_dq[1]`) | the datasheets do not say what it selects; the data lines are released while the module is not ready |
| ESP SPI slave command bytes and dummy clocks | not in the datasheets; taken from the existing code, which runs against an ESP32-C5 dev board |
| Headstage LVDS levels against `LVDS_25` | the RHD2164 datasheet defers to the RHD2000 series one, which has not been read |
| Headstage sampling phase | must be scanned for each board and cable; the reset value will not suit a 1 m cable |
| `SPI_DIV` 1 on real headstages | legal by the datasheet, not yet proven; reset value is 3 |
| Codec ratio on this board | the public data sets rank codecs but do not predict the board's rate; channel order matters (shuffled channels: 1.51 instead of 1.64). Measure on board recordings before the format is frozen |
| FPGA reset as seen in the records | the records alone do not always show that the FPGA was reset; the PC and card software must keep data from before and after a reset apart (`CODEC.md` section 6) |
| One backfill range | a small RANGE for old data followed by one live drop makes the range run from the old data to now, most of it already delivered; on a slow link the reader can then be overtaken. A second range for live drops would fix it. Not built |
| Card spill with firmware that sends no ACK | "oldest data not yet acknowledged" is then the oldest data in the ring, so each spill session starts with up to 32 MB that was mostly delivered |
| End of a spill session | the session closes a fixed time (`spill_ticks`) after the link is back, whether or not the card reader has caught up. What is not yet on the card then goes out over the link only (as backfill, as long as the ring still holds it). So the card image of a spill is not a complete copy of the outage; it is as stream_ctrl was specified, and the owner should say if the session ought to wait for the reader |
| Settings through the core | `link_src` 2, the ring override, `psram_fast`, `xfer_fixed`, `sector_load` and `imu_clkin_en` are proven in their modules' benches and up to the module's port in `rev1_core` (`tb_rev1_core_wiring`), not as behaviour through the whole core. Try each on the first board (`BRINGUP.md`) |
| Reset during a sensor transfer | `sens_sclk` goes high and `sens_mosi` low together, which can break the data-line rule of section 5.6 once. Not expected to matter; watch for it on the bench |

**Which rates fit.** One 128-channel RAW16 record is 284 bytes; with the
codec the public data sets average 1.52 times less.

| Sampling | Raw | With the codec (about) |
|---|---|---|
| 2,000 samples/s (the design rate) | 0.57 MB/s | 0.37 MB/s |
| 8,100 samples/s (`SPI_DIV` 3, the reset value) | 2.3 MB/s | 1.5 MB/s |
| 16,300 samples/s (`SPI_DIV` 1) | 4.64 MB/s | 3.1 MB/s |

| Path | Carries | So |
|---|---|---|
| PSRAM at 24 MHz, writer and both readers | 3.26 MB/s | fine to 8,100 samples/s raw; at 16,300 raw the card reader falls behind and loses data |
| PSRAM at 48 MHz, writer and both readers | 6.33 MB/s | fine at every rate. 48 MHz closes on paper (`reports/pads.md`); not yet proven on the board |
| Link to the ESP at 8 MHz, four lines | under 4 MB/s on the wire, less after gaps | fine at the design rate; the radio beyond it is the narrowest part of all |
| Card at 12 MHz, one line | under 1.5 MB/s | fine at the design rate; cannot record raw data at 8,100 samples/s or more. 24 MHz (`FAST_DIV` 2) is not an option on the board: 1.7 ns would be left for traces and socket (`reports/pads.md`) |

**Delay inside the FPGA.** Measured in simulation (`tb_rev1_core_latency`,
10 to 15 records per case), from the tick a sample is captured (`t_cap`) to
the end of the transfer that carries it, at 2,000 samples/s, an 8 MHz link
and the 5 ms transfer timeout. FPGA share only: the ESP, the radio and the
PC come on top.

| Records per transfer (`xfer_recs`) | Raw: median, most | Coded: median, most |
|---|---|---|
| 1 | 83 us, 83 us | 52 us, 91 us |
| 5 (the reset value) | 1.37 ms, 2.37 ms | 1.19 ms, 2.24 ms |

With one record per transfer the FPGA uses under 0.1 ms of the 5 ms budget.
With five, a record waits for the four after it: that wait is the whole
figure, and it is a setting (`LINK_CTRL`), traded against the ESP's cost per
transfer. The codec adds about 5 us before the transfer and saves more than
that in its length.

Not built, noted by the last package's author: the link, card and sensor
counters can only be zeroed by a reset; PSRAM start-up runs once, so a chip
that failed its identity check is not retried until the reset button.

A simulation model written from the same assumption as the design proves the
logic, not the assumption. Say so wherever it applies.
