# M7A brief: the Rev1 register block (`rev1_regs`) and `REGISTERS.md`

## 1. Purpose

`rev1_regs` answers registers `40` to `7F` on the extension bus of `ctrl_regs`. It holds
every setting of the Rev1 modules and shows every status and counter they give out,
as plain ports. One table in a Python script is the source of the RTL's constants,
of the list the testbench walks, and of `REGISTERS.md`.

Sources: `DESIGN.md` 5, 6, 7, 8, 10; `briefs/M1A.md` 3.2; `fpga/rtl/rx/ctrl_regs.sv`; `CONTRACTS.md`
section 4; the port lists of `psram_qpi`, `ring_top`, `emg_stage`, `rec_mux`, `backchan_rx`, `port_sel`,
`sd_spi_writer`, `sens_reader` (from the code), `stream_ctrl` (from `briefs/M6B.md`; the code, still being
written, has the same ports) and `link_tx` (from `status/mac.md`, "Desktop takes M5"; no code yet).

## 2. Files

All new. No existing file changes.

| File | What |
|---|---|
| `fpga/rtl/rev1/rev1_regs.sv` | the module, written by hand |
| `tools/rev1/gen_rev1_regs.py` | the table and the generator |
| `fpga/rtl/rev1/rev1_regs_map.svh` | generated: constants for the RTL |
| `fpga/sim/tb_rev1_regs_walk.svh` | generated: the DUT instance and the walk list for the bench |
| `docs/rev1/REGISTERS.md` | generated: the map for host and firmware authors |
| `fpga/sim/tb_rev1_regs.sv` | the testbench, written by hand |
| `fpga/sim/rev1/tb_rev1_regs.f` | manifest |

## 3. The design

### 3.1 The map

Rules:

- **RW** register: holds settings, may also hold strobe bits. A write stores the setting
  bits, ignores all other bits, and answers `ok`. A read gives the settings; strobe bits
  and unused bits read 0.
- **W1 strobe** bit: writing 1 gives one pulse of one clock on its port. Writing 0 does
  nothing. So reading a register, changing a bit and writing it back never fires one.
- **RO** register: a read gives the ports as they are in the clock of `ext_rd`. Unused bits read
  0. A write answers `err` and changes nothing.
- An address not in the map answers `err` to both.
- **Minimum**: two fields store their minimum when a smaller value is written, and still
  answer `ok`, as `SPI_DIV` does: `xfer_recs` (1) and `qspi_div` (2).
- No register mixes RO fields with the other kinds.

58 addresses are used: 17 RW, 41 RO. There are 34 setting fields, 7 strobes and 68 status
fields. Spare, one per group: `47`, `53`, `5E`, `65`, `6F`, `7F`.

The Reset column is the whole word. In the RO rows it is empty.

**core and EMG**

| Addr | Name | Access | Reset | Bits | Field = port | Meaning |
|---|---|---|---|---|---|---|
| `40` | `CORE_CTRL` | RW | `00000000` | 0 | `stream_en` | 1: records may leave: `stream_ctrl.enable` and `link_tx.enable` |
|  |  | RW |  | 1 | `bc_en` | 1: listen to messages from the ESP (`backchan_rx.enable`) |
|  |  | RW |  | 4 | `port_ovr_en` | 1: `port_ovr` picks the headstage port, the switch is ignored |
|  |  | RW |  | 6:5 | `port_ovr` | 0 to 3 = port A to D |
|  |  | W1 strobe |  | 8 | `clr_counters` | zero the counters of `ring_top`, `stream_ctrl`, `backchan_rx` |
|  |  | W1 strobe |  | 9 | `clr_emg` | `emg_stage.clear`: zero its counters, restart `seq` and the codec |
| `41` | `EMG_CTRL` | RW | `01000000` | 0 | `codec_en` | 1: codec on |
|  |  | RW |  | 31:16 | `key_interval` | samples per keyframe; 0 and 1 = every sample |
| `42` | `CORE_STAT` | RO |  | 1:0 | `active_port` | headstage port in use |
|  |  | RO |  | 4 | `link_pin` | level of `sdio_d[2]`, synchronised, not inverted |
|  |  | RO |  | 5 | `link_busy` | `link_tx.busy` |
| `43` | `EMG_OVERRUNS` | RO |  | 31:0 | `emg_overruns` | samples dropped before the codec |
| `44` | `EMG_KEYFRAMES` | RO |  | 31:0 | `emg_keyframes` | keyframes offered |
| `45` | `EMG_FALLBACKS` | RO |  | 31:0 | `emg_raw_fallbacks` | samples sent raw because the coded form was too long |
| `46` | `EMG_SEQ` | RO |  | 31:0 | `emg_seq` | `seq` the next EMG record will get |

**ring memory**

| Addr | Name | Access | Reset | Bits | Field = port | Meaning |
|---|---|---|---|---|---|---|
| `48` | `RING_CTRL` | RW | `00003030` | 0 | `psram_fast` | PSRAM bus: 0 = 24 MHz, 1 = 48 MHz |
|  |  | RW |  | 7:4 | `psram_rd_phase` | PSRAM read sampling delay, clocks |
|  |  | RW |  | 8 | `ring_ovr_en` | 1: use `ring_ovr` instead of the start-up result. Taken only while stopped; empties the ring |
|  |  | RW |  | 13:12 | `ring_ovr` | chips to use, one bit each; a chip that failed its identity check is never used |
| `49` | `RING_STAT` | RO |  | 0 | `ring_ready` | records are being taken |
|  |  | RO |  | 1 | `ring_tested` | the line test has finished |
|  |  | RO |  | 2 | `ring_half` | chips used as 8 MB parts |
|  |  | RO |  | 3 | `psram_init_done` | start-up has been tried on every chip |
|  |  | RO |  | 5:4 | `psram_chip_ok` | identity check passed, per chip |
|  |  | RO |  | 7:6 | `ring_chips` | chips in use |
|  |  | RO |  | 9:8 | `ring_test_fail` | identity right but line test failed, per chip |
|  |  | RO |  | 16:12 | `ring_bytes_log2` | log2 of the ring size in bytes; 0 = no ring |
|  |  | RO |  | 20 | `rda_busy` | reader A (backfill) runs |
|  |  | RO |  | 21 | `rdb_busy` | reader B (card) runs |
| `4A` | `PSRAM_ID0` | RO |  | 23:0 | `psram_id0` | chip 0 identity, byte 0 lowest |
| `4B` | `PSRAM_ID1` | RO |  | 23:0 | `psram_id1` | chip 1 identity, byte 0 lowest |
| `4C` | `WR_DONE_OFF` | RO |  | 31:0 | `wr_done_off` | end of the last record completely in the ring |
| `4D` | `OLDEST_OFF` | RO |  | 31:0 | `oldest_off` | oldest offset still worth asking for |
| `4E` | `RING_DROPS` | RO |  | 31:0 | `ring_drops` | records the ring did not take |
| `4F` | `RDA_CUR` | RO |  | 31:0 | `rda_cur` | reader A: everything before this was sent or lost |
| `50` | `RDA_LOST` | RO |  | 31:0 | `rda_lost` | reader A: bytes skipped |
| `51` | `RDB_CUR` | RO |  | 31:0 | `rdb_cur` | reader B: everything before this was sent or lost |
| `52` | `RDB_LOST` | RO |  | 31:0 | `rdb_lost` | reader B: bytes skipped, so missing on the card |

**ESP link**

| Addr | Name | Access | Reset | Bits | Field = port | Meaning |
|---|---|---|---|---|---|---|
| `54` | `LINK_CTRL` | RW | `00000605` | 3:0 | `xfer_recs` | live records per transfer; 1 = lowest delay. 0 is stored as 1 |
|  |  | RW |  | 4 | `xfer_fixed` | 1: pad every transfer to 1,420 bytes |
|  |  | RW |  | 15:8 | `qspi_div` | ESP bus clock = 96 MHz / (2 x this). 0 and 1 are stored as 2 |
| `55` | `XFER_TIMEOUT` | RW | `00075300` | 31:0 | `xfer_timeout` | ticks after which a part-filled transfer goes out |
| `56` | `XFERS_SENT` | RO |  | 31:0 | `xfers_sent` | transfers sent |
| `57` | `RECS_LIVE` | RO |  | 31:0 | `recs_live` | live records sent |
| `58` | `RECS_BACKFILL` | RO |  | 31:0 | `recs_backfill` | backfill records sent |
| `59` | `LIVE_DROPS` | RO |  | 31:0 | `live_drops` | live records not taken by the link |
| `5A` | `BYTES_SENT` | RO |  | 31:0 | `bytes_sent` | bytes sent |
| `5B` | `BC_GOOD` | RO |  | 31:0 | `bc_msgs_good` | messages from the ESP accepted |
| `5C` | `BC_UNKNOWN` | RO |  | 31:0 | `bc_msgs_unknown` | good messages of an unknown type |
| `5D` | `BC_ERRS` | RO |  | 15:0 | `bc_err_crc` | messages with a wrong CRC, low 16 bits |
|  |  | RO |  | 31:16 | `bc_err_frame` | framing errors, low 16 bits |

**card**

| Addr | Name | Access | Reset | Bits | Field = port | Meaning |
|---|---|---|---|---|---|---|
| `5F` | `SD_CTRL` | RW | `00000000` | 0 | `sd_enable` | 1: card interface on |
|  |  | RW |  | 1 | `sd_cd_inv` | card detect: 0 = low means present, 1 = high means present |
|  |  | W1 strobe |  | 8 | `sd_init_go` | run card start-up; clears the error code |
|  |  | W1 strobe |  | 9 | `sd_sector_load` | next sector to write <= `SD_SECTOR_IN`; ignored while a session is open |
| `60` | `SD_SECTOR_IN` | RW | `00000800` | 31:0 | `sd_sector_in` | sector for `sd_sector_load` |
| `61` | `SD_STAT` | RO |  | 0 | `sd_card_present` | a card is in the socket |
|  |  | RO |  | 1 | `sd_init_ok` | start-up succeeded |
|  |  | RO |  | 2 | `sd_is_sdhc` | the card is block addressed |
|  |  | RO |  | 3 | `sd_busy` | `sd_spi_writer.busy` |
|  |  | RO |  | 4 | `sd_sess_open` | a session is open |
|  |  | RO |  | 15:8 | `sd_err_code` | error code, table below |
| `62` | `SD_NEXT_SECTOR` | RO |  | 31:0 | `sd_next_sector` | next sector to be written |
| `63` | `SD_WRITTEN` | RO |  | 31:0 | `sd_sectors_written` | sectors written |
| `64` | `SD_MAX_BUSY` | RO |  | 31:0 | `sd_max_busy_ticks` | longest wait for the card, ticks |

**sensors**

| Addr | Name | Access | Reset | Bits | Field = port | Meaning |
|---|---|---|---|---|---|---|
| `66` | `SENS_CTRL` | RW | `00000000` | 0 | `imu_en` | IMU on |
|  |  | RW |  | 1 | `mag_en` | magnetometer on |
|  |  | RW |  | 2 | `imu_clkin_en` | 1: 32 kHz clock to the IMU. Needs a new `sens_init_go` |
|  |  | W1 strobe |  | 8 | `sens_init_go` | run the set-up lists of the enabled devices |
| `67` | `IMU_PERIOD` | RW | `00000000` | 31:0 | `imu_period` | ticks between IMU reads; 0 = on its interrupt |
| `68` | `MAG_PERIOD` | RW | `00000000` | 31:0 | `mag_period` | ticks between magnetometer reads; 0 = on its interrupt |
| `69` | `SENS_WD` | RW | `00493e00` | 31:0 | `sens_wd_ticks` | interrupt mode: read anyway after this long; 0 = off |
| `6A` | `SENS_PT` | RW | `00000000` | 7:0 | `pt_wdata` | byte to write |
|  |  | RW |  | 15:8 | `pt_reg` | sensor register; bit 7 is ignored |
|  |  | RW |  | 16 | `pt_dev` | 0 IMU, 1 magnetometer |
|  |  | RW |  | 17 | `pt_read` | 1 read, 0 write |
|  |  | W1 strobe |  | 24 | `pt_go` | do the access described by this same write |
| `6B` | `SENS_STAT` | RO |  | 7:0 | `imu_id` | IMU identity byte |
|  |  | RO |  | 15:8 | `mag_id` | magnetometer identity byte |
|  |  | RO |  | 23:16 | `pt_rdata` | byte read by the last pass-through read |
|  |  | RO |  | 24 | `imu_id_ok` | IMU identity as expected |
|  |  | RO |  | 25 | `mag_id_ok` | magnetometer identity as expected |
|  |  | RO |  | 26 | `sens_init_done` | set-up finished |
|  |  | RO |  | 27 | `pt_busy` | a pass-through access is waiting or running |
| `6C` | `IMU_COUNT` | RO |  | 31:0 | `imu_count` | IMU readings |
| `6D` | `MAG_COUNT` | RO |  | 31:0 | `mag_count` | magnetometer readings |
| `6E` | `SENS_ERRS` | RO |  | 15:0 | `sens_overruns` | readings dropped, the last was still waiting; low 16 bits |
|  |  | RO |  | 31:16 | `sens_timeouts` | reads started by the watchdog; low 16 bits |

**stream_ctrl**

| Addr | Name | Access | Reset | Bits | Field = port | Meaning |
|---|---|---|---|---|---|---|
| `70` | `SC_CTRL` | RW | `00000000` | 1:0 | `link_src` | link is up: 0 always, 1 by LINK message, 2 by the link pin, 3 as 0 |
|  |  | RW |  | 2 | `link_pin_inv` | 0: pin low = up, 1: pin high = up |
|  |  | RW |  | 5:4 | `sd_mode` | card: 0 off, 1 record everything, 2 spill, 3 as 0 |
|  |  | W1 strobe |  | 8 | `rng_go` | send `RNG_FROM` to `RNG_TO` again, as a RANGE message would |
| `71` | `SPILL_TICKS` | RW | `05b8d800` | 31:0 | `spill_ticks` | how long the link must be down (or up again) before a spill session opens (or closes) |
| `72` | `STATUS_PERIOD` | RW | `00000000` | 31:0 | `status_period` | ticks between STATUS records; 0 = never |
| `73` | `RNG_FROM` | RW | `00000000` | 31:0 | `rng_from` | first offset for `rng_go` |
| `74` | `RNG_TO` | RW | `00000000` | 31:0 | `rng_to` | end offset for `rng_go`, not included |
| `75` | `SC_STATE` | RO |  | 31:0 | `sc_state` | state word, table below |
| `76` | `ACK_OFF` | RO |  | 31:0 | `ack_off` | last ACK accepted |
| `77` | `BF_FROM` | RO |  | 31:0 | `bf_from` | backfill range, start |
| `78` | `BF_TO` | RO |  | 31:0 | `bf_to` | backfill range, end |
| `79` | `Q_FROM` | RO |  | 31:0 | `q_from` | waiting range, start |
| `7A` | `Q_TO` | RO |  | 31:0 | `q_to` | waiting range, end |
| `7B` | `BACKFILL_LOST` | RO |  | 31:0 | `backfill_lost` | bytes that can no longer be sent |
| `7C` | `SC_RANGES` | RO |  | 15:0 | `n_ranges` | ranges taken, low 16 bits |
|  |  | RO |  | 31:16 | `n_ignored` | messages not acted on, low 16 bits |
| `7D` | `SC_CUTS` | RO |  | 15:0 | `n_clipped` | ranges cut, low 16 bits |
|  |  | RO |  | 31:16 | `n_replaced` | waiting ranges overwritten, low 16 bits |
| `7E` | `SC_SESSIONS` | RO |  | 15:0 | `n_sess` | card sessions opened, low 16 bits |
|  |  | RO |  | 31:16 | `n_sess_err` | card sessions that ended in an error, low 16 bits |

### 3.2 `rev1_regs`: ports

There are no parameters. The port order is the table's order. Port names are the field names. The
comment gives address, bits and a reset value that is not 0. In the file, add a short meaning
where the name does not say it.

```systemverilog
module rev1_regs (
    input  wire        clk,                 // 96 MHz
    input  wire        rst_n,               // synchronous, active low

    // extension bus, from ctrl_regs (DESIGN.md section 7)
    input  wire        ext_wr,              // one clock: write ext_wdata to ext_addr
    input  wire        ext_rd,              // one clock: read ext_addr
    input  wire [7:0]  ext_addr,            // 40 to 7F
    input  wire [31:0] ext_wdata,
    output reg         ext_ack,             // the clock after the strobe: 1 = accepted
    output reg  [31:0] ext_rdata,           // valid with ext_ack after a read

    // ---- core and EMG ----
    output wire        stream_en,           // 40[0]
    output wire        bc_en,               // 40[1]
    output wire        port_ovr_en,         // 40[4]
    output wire [1:0]  port_ovr,            // 40[6:5]
    output reg         clr_counters,        // 40[8] strobe
    output reg         clr_emg,             // 40[9] strobe
    output wire        codec_en,            // 41[0]
    output wire [15:0] key_interval,        // 41[31:16] reset 256
    input  wire [1:0]  active_port,         // 42[1:0]
    input  wire        link_pin,            // 42[4]
    input  wire        link_busy,           // 42[5]
    input  wire [31:0] emg_overruns,        // 43
    input  wire [31:0] emg_keyframes,       // 44
    input  wire [31:0] emg_raw_fallbacks,   // 45
    input  wire [31:0] emg_seq,             // 46

    // ---- ring memory ----
    output wire        psram_fast,          // 48[0]
    output wire [3:0]  psram_rd_phase,      // 48[7:4] reset 3
    output wire        ring_ovr_en,         // 48[8]
    output wire [1:0]  ring_ovr,            // 48[13:12] reset 3
    input  wire        ring_ready,          // 49[0]
    input  wire        ring_tested,         // 49[1]
    input  wire        ring_half,           // 49[2]
    input  wire        psram_init_done,     // 49[3]
    input  wire [1:0]  psram_chip_ok,       // 49[5:4]
    input  wire [1:0]  ring_chips,          // 49[7:6]
    input  wire [1:0]  ring_test_fail,      // 49[9:8]
    input  wire [4:0]  ring_bytes_log2,     // 49[16:12]
    input  wire        rda_busy,            // 49[20]
    input  wire        rdb_busy,            // 49[21]
    input  wire [23:0] psram_id0,           // 4A[23:0]
    input  wire [23:0] psram_id1,           // 4B[23:0]
    input  wire [31:0] wr_done_off,         // 4C
    input  wire [31:0] oldest_off,          // 4D
    input  wire [31:0] ring_drops,          // 4E
    input  wire [31:0] rda_cur,             // 4F
    input  wire [31:0] rda_lost,            // 50
    input  wire [31:0] rdb_cur,             // 51
    input  wire [31:0] rdb_lost,            // 52

    // ---- ESP link ----
    output wire [3:0]  xfer_recs,           // 54[3:0] reset 5
    output wire        xfer_fixed,          // 54[4]
    output wire [7:0]  qspi_div,            // 54[15:8] reset 6
    output wire [31:0] xfer_timeout,        // 55 reset 480000
    input  wire [31:0] xfers_sent,          // 56
    input  wire [31:0] recs_live,           // 57
    input  wire [31:0] recs_backfill,       // 58
    input  wire [31:0] live_drops,          // 59
    input  wire [31:0] bytes_sent,          // 5A
    input  wire [31:0] bc_msgs_good,        // 5B
    input  wire [31:0] bc_msgs_unknown,     // 5C
    input  wire [15:0] bc_err_crc,          // 5D[15:0]
    input  wire [15:0] bc_err_frame,        // 5D[31:16]

    // ---- card ----
    output wire        sd_enable,           // 5F[0]
    output wire        sd_cd_inv,           // 5F[1]
    output reg         sd_init_go,          // 5F[8] strobe
    output reg         sd_sector_load,      // 5F[9] strobe
    output wire [31:0] sd_sector_in,        // 60 reset 2048
    input  wire        sd_card_present,     // 61[0]
    input  wire        sd_init_ok,          // 61[1]
    input  wire        sd_is_sdhc,          // 61[2]
    input  wire        sd_busy,             // 61[3]
    input  wire        sd_sess_open,        // 61[4]
    input  wire [7:0]  sd_err_code,         // 61[15:8]
    input  wire [31:0] sd_next_sector,      // 62
    input  wire [31:0] sd_sectors_written,  // 63
    input  wire [31:0] sd_max_busy_ticks,   // 64

    // ---- sensors ----
    output wire        imu_en,              // 66[0]
    output wire        mag_en,              // 66[1]
    output wire        imu_clkin_en,        // 66[2]
    output reg         sens_init_go,        // 66[8] strobe
    output wire [31:0] imu_period,          // 67
    output wire [31:0] mag_period,          // 68
    output wire [31:0] sens_wd_ticks,       // 69 reset 4800000
    output wire [7:0]  pt_wdata,            // 6A[7:0]
    output wire [7:0]  pt_reg,              // 6A[15:8]
    output wire        pt_dev,              // 6A[16]
    output wire        pt_read,             // 6A[17]
    output reg         pt_go,               // 6A[24] strobe
    input  wire [7:0]  imu_id,              // 6B[7:0]
    input  wire [7:0]  mag_id,              // 6B[15:8]
    input  wire [7:0]  pt_rdata,            // 6B[23:16]
    input  wire        imu_id_ok,           // 6B[24]
    input  wire        mag_id_ok,           // 6B[25]
    input  wire        sens_init_done,      // 6B[26]
    input  wire        pt_busy,             // 6B[27]
    input  wire [31:0] imu_count,           // 6C
    input  wire [31:0] mag_count,           // 6D
    input  wire [15:0] sens_overruns,       // 6E[15:0]
    input  wire [15:0] sens_timeouts,       // 6E[31:16]

    // ---- stream_ctrl ----
    output wire [1:0]  link_src,            // 70[1:0]
    output wire        link_pin_inv,        // 70[2]
    output wire [1:0]  sd_mode,             // 70[5:4]
    output reg         rng_go,              // 70[8] strobe
    output wire [31:0] spill_ticks,         // 71 reset 96000000
    output wire [31:0] status_period,       // 72
    output wire [31:0] rng_from,            // 73
    output wire [31:0] rng_to,              // 74
    input  wire [31:0] sc_state,            // 75
    input  wire [31:0] ack_off,             // 76
    input  wire [31:0] bf_from,             // 77
    input  wire [31:0] bf_to,               // 78
    input  wire [31:0] q_from,              // 79
    input  wire [31:0] q_to,                // 7A
    input  wire [31:0] backfill_lost,       // 7B
    input  wire [15:0] n_ranges,            // 7C[15:0]
    input  wire [15:0] n_ignored,           // 7C[31:16]
    input  wire [15:0] n_clipped,           // 7D[15:0]
    input  wire [15:0] n_replaced,          // 7D[31:16]
    input  wire [15:0] n_sess,              // 7E[15:0]
    input  wire [15:0] n_sess_err           // 7E[31:16]
);
```

Every status input must already be in the 96 MHz domain. Sixteen-bit counter ports take the low
16 bits of a 32-bit counter: `rev1_core` connects `[15:0]`.

**Reset values.** RW registers: the map. `ext_ack`, `ext_rdata` and all strobes: 0.

### 3.3 `rev1_regs`: behaviour

E0, E1, E2 are the clock edges of `briefs/M1A.md` 3.2. "Clock E1" is the time from edge E1 to E2.

| Edge | `ctrl_regs` | `rev1_regs` |
|---|---|---|
| E0 | raises `ext_rd` or `ext_wr`, loads address and data | |
| E1 | drops the strobe | read: `ext_rdata <=` the word, `ext_ack <=` address in the map. Write: `ext_ack <=` address is RW, store the settings, `strobe port <=` its data bit |
| E2 | samples `ext_ack`, `ext_rdata` | `ext_ack <= 0`, strobe ports `<= 0` |

```
clock edge      E0    E1    E2
ext_wr        __/-----\_________
ext_ack       ________/-----\___
strobe port   ________/-----\___      only if its data bit was 1
setting port  old old old|new new      changes at E1, together with the strobe
```

- **A strobe and the settings of the same write reach the ports in the same clock.** Modules rely on
  this: `sens_reader` takes `pt_dev`, `pt_read`, `pt_reg`, `pt_wdata` in the clock of `pt_go`, and
  `imu_en`, `mag_en`, `imu_clkin_en` in the clock of `sens_init_go`; `sd_spi_writer` wants `enable`
  high in the clock of `init_go`.
- `ext_ack` is 0 in every clock that does not follow a strobe. It is a flip-flop, never combinational.
- `ext_rdata` may load on every clock; only the clock after `ext_rd` matters.
- There is no state machine and no memory. The only states are the 17 registers.
- Both strobes are never high together (`ctrl_regs` guarantees it); do not handle it.
- `rst_n` low wins over a strobe in the same clock: nothing is stored, no ack.

**Shape of the code.**

1. `` `include "rev1_regs_map.svh" `` inside the module body, as `sens_reader.sv` includes its script. The runner
   passes `-I fpga/rtl/rev1`; the Vivado scripts pass that folder too.
2. One `reg [31:0] r_<name>` per RW register. Write: `r_x <= ext_wdata & WM_X`. The bits outside the
   mask are constant 0 and synthesis removes them.
3. The two minimums are a second assignment after that one: compare the field of
   `ext_wdata` (unsigned, 4 or 8 bits) with `MIN_...`.
4. Setting ports: `assign psram_rd_phase = r_ring_ctrl[F_RING_CTRL_PSRAM_RD_PHASE +: 4];`
5. Each RO word is a named `wire [31:0] v_<name>`: the OR of `32'(port) << F_...` for its fields.
6. Read multiplexer: one `always_comb` with a `case (ext_addr)` giving `rdata`, `hit` and `whit` (writable),
   with defaults for all three so there is no latch; then the register. Use the
   `A_...` constants, never a bare address.
7. The strobe ports get `<= 1'b0` at the top of the clocked process, like the strobes in `ctrl_regs`.

**Expected depth.** The read path is `ext_addr` flip-flop, a 64-to-1 multiplexer, `ext_rdata` flip-flop. In
7-series that is a 16-to-1 per bank (one LUT level plus F7 and F8) and a 4-to-1 across banks
(second LUT): **2 LUT levels plus F7/F8, 3 at most**. The address lines have a fan-out of several
hundred, so routing will dominate. The write path is a 7- or 8-input decode to clock enables: 2 levels. Size
about 400 flip-flops and 600 LUTs. These are estimates; nothing was synthesised.

There is no spare clock in this path: the address appears at E0 and the data must be in a flip-flop at E1. If
Vivado finds it too slow, first write the multiplexer as four 16-way ones selected by
`ext_addr[5:4]`. If that is not enough, ask before changing the timing.

### 3.4 Wiring, for M7B

Put this table's facts in the module header in short form. Ports not listed connect to the port
of the same name in their module.

| Port here | Goes to or comes from |
|---|---|
| `stream_en` | `stream_ctrl.enable`, `link_tx.enable` |
| `bc_en`, `bc_msgs_good`, `bc_msgs_unknown`, `bc_err_crc`, `bc_err_frame` | `backchan_rx.enable`, `msgs_good`, `msgs_unknown`, `err_crc[15:0]`, `err_frame[15:0]` |
| `port_ovr_en`, `port_ovr`, `active_port` | `port_sel.ovr_en`, `ovr_port`, `active_port`: in the board top, `core_ovr_en`, `core_ovr_port`, `core_active_port` |
| `clr_counters` | ORed with `ctrl_regs.clear_counters_stb`: `ring_top.clear`, `stream_ctrl.clear`, `backchan_rx.clear` |
| `clr_emg` | ORed with `ctrl_regs.clear_counters_stb`: `emg_stage.clear`. **Never** `rec_mux.seq_clr`, which `emg_stage.seq_clr` drives (`briefs/C2.md` 3.5) |
| `codec_en`, `key_interval` | `emg_stage`. Its `flag_codec` stays tied to 0 |
| `link_pin` | `sdio_d[2]` after a two-flop synchroniser in `rev1_core`; the same net feeds `stream_ctrl.link_pin` |
| `link_busy` | `link_tx.busy` |
| `psram_fast`, `psram_rd_phase`, `psram_init_done`, `psram_chip_ok` | `psram_qpi.fast`, `rd_phase`, `init_done`, `chip_ok` |
| `psram_id0`, `psram_id1` | `psram_qpi.chip_id[23:0]`, `chip_id[47:24]` |
| `ring_ovr_en`, `ring_ovr` | `ring_top.chips_ovr_en`, `chips_ovr` |
| `sd_enable` | `sd_spi_writer.enable` and `stream_ctrl.sd_enable` |
| `sd_cd_inv` | `sd_spi_writer.sd_cd_n = pad ^ sd_cd_inv` |
| `sd_init_go`, `sd_sector_load`, `sd_sector_in` | `sd_spi_writer.init_go`, `sector_load`, `sector_in` |
| `sd_card_present`, `sd_is_sdhc`, `sd_sess_open`, `sd_err_code`, `sd_next_sector`, `sd_sectors_written`, `sd_max_busy_ticks` | the same names there without `sd_`. `sd_init_ok` and `sd_busy` are its `init_ok` and `busy` |
| `sens_init_go`, `sens_wd_ticks`, `sens_init_done`, `sens_overruns`, `sens_timeouts` | `sens_reader.init_go`, `wd_ticks`, `init_done`, `overruns[15:0]`, `timeouts[15:0]` |
| `sc_state` | `stream_ctrl.state` |
| `n_ranges` and the other `n_` ports | `stream_ctrl`, bits `[15:0]` |

Outputs of those modules that have no register, on purpose:

- `stream_ctrl.bf_pending`, `q_pending`, `link_en`: they are bits 4, 6 and 0 of `sc_state`.
- Strobes and the values that go with them (`live_drop`, `drop_off`, `ring_drop`, `rda_skip`, `ack_stb` and so on), record
  streams, bus and pad signals. Their effects are counted.
- Lamps: `DESIGN.md` 6 defines them with no setting. They need `run` (register `00`), the link check
  and chip select, none of which comes from here.

`ring_top.stopped` has no register. `rev1_core` makes it from the run and streaming bits.

### 3.5 `gen_rev1_regs.py`

```
gen_rev1_regs.py                 write the three generated files
gen_rev1_regs.py --check         compare; exit 1 if any is missing or differs, or if the port check fails
gen_rev1_regs.py --root DIR      work on DIR instead of the repository (for scratch copies)
```

Style of `tools/gen_contract.py`. Standard library only. Files are UTF-8 with LF line ends and one final
newline; compare bytes. Each starts with a "GENERATED by ... DO NOT EDIT" line. No date, no path.

**The table**: a list of groups; each has a title and its registers in address order. A register has address,
name and fields. A field has port name, high bit, low bit, kind (`rw`, `stb`, `ro`), reset, minimum or
none, meaning. Section 3.1 is its content, word for word.

**Self-check of the table on every run**, each fault with a clear message and exit 2: address outside `40` to
`7F` or used twice; register or port name used twice; fields that overlap or leave the word; a strobe
wider than 1 bit; RO mixed with other kinds; a reset or minimum that does not fit, or a reset
below the minimum; a group without a spare address (the free address belongs to the group before it).

**Port check, with `--check` only.** Read `rev1_regs.sv`, strip `//` comments, take every
`input|output`, `wire|reg`, optional `[h:0]`, name between `module rev1_regs (` and `);`. Apart from the eight clock,
reset and bus ports, the list must equal the table's in name, direction, width **and order**. Name the
first difference. Without this, Icarus only warns about a wrong width, and an extra port not at all.

**`rev1_regs_map.svh`**, for each register `X` and field `P` (upper case):

```systemverilog
localparam logic [7:0]  A_LINK_CTRL   = 8'h54;
localparam logic [31:0] RST_LINK_CTRL = 32'h00000605;   // RW registers only
localparam logic [31:0] WM_LINK_CTRL  = 32'h0000FF1F;   // RW only: the setting bits
localparam int F_LINK_CTRL_XFER_RECS  = 0;              // low bit of the field, all kinds
localparam int F_LINK_CTRL_QSPI_DIV   = 8;
localparam int MIN_LINK_CTRL_XFER_RECS = 1;             // only where there is one
```

**`tb_rev1_regs_walk.svh`**, included in the body of the bench. The bench declares, before the include, `clk`, `rst_n`, the bus
nets and three flat vectors of 64 words; word i is address `40` + i at bits `[32*i +: 32]`:

| Vector | Driven by | Holds |
|---|---|---|
| `wire [2047:0] pv` | the DUT's setting ports | each at its register's address and bits |
| `wire [2047:0] sv` | the DUT's strobe ports | the same |
| `reg [2047:0] drv` | the bench | what the status ports are fed |

The file contains:

- `localparam integer WALK_N_MAPPED, WALK_N_RW, WALK_N_RO, WALK_N_STB;`
- the instance `rev1_regs u_dut (...)` with every port by name, for example
  `.psram_rd_phase(pv[260 +: 4])` (word 8, bit 4) and `.ring_drops(drv[448 +: 32])`;
- plain functions of a 6-bit index: `walk_kind` (0 not in the map, 1 RW, 2 RO), `walk_reset`, `walk_rwmask`, `walk_stbmask`,
  `walk_romask`, and `walk_store(i, d)`: what the register holds after `d` is written, minimums applied.

Bits of `pv` and `sv` with no port float, so the bench always masks with `walk_rwmask` and `walk_stbmask`.

**`REGISTERS.md`**, in this order:

1. What it is, who reads it, and that `00` to `2B` are in `CONTRACTS.md` section 4. The two line forms and `err`.
2. The rules of 3.1.
3. The map, one table per group, columns as in 3.1. Large reset values also in decimal with their
   time at 96 MHz.
4. **State word** (`75`): the bit table of `briefs/M6B.md` 3.7, as a second list in the script.
5. **Card error codes** (`61` bits 15:8): 0 to 13 as in the header of `sd_spi_writer.sv`. The code stays until
   `sd_init_go`; the first one wins; no session opens while it is not 0.
6. **How to**, short lists of register writes:
   - Start streaming: settings, then `stream_en`, then `CTRL.run`.
   - Card: set `sd_cd_inv` first if needed and check `sd_card_present`; then `sd_enable` with `sd_init_go`; wait for
     `sd_init_ok`; optionally `SD_SECTOR_IN` and `sd_sector_load`; then `sd_mode`. A changed polarity
     takes about 1 ms (debounce) to show, so do not start the card in that same write.
   - Sensors: enables with `sens_init_go`, then wait for `sens_init_done`. A device enabled later, or a
     change of `imu_clkin_en`, needs a new `sens_init_go`.
   - Resend: `RNG_FROM`, `RNG_TO`, then `rng_go`. Offsets must be record boundaries.
   - PSRAM at 48 MHz and the read phase: change them only while streaming, sampling and sensors
     are stopped. The phase acts at once on the next burst.
   - Ring override: taken only while stopped and both readers are idle; it empties the ring.
7. **Pass-through warnings.** (a) A write to the IMU's bank register `76h` moves the sample reads to the wrong
   bank until `76h` is written back to 0: do both. (b) A write that resets the IMU, or that touches `7Bh` in bank 1, can
   make pin 9 an output while the FPGA drives it: run `sens_init_go` after a reset and leave `7Bh` alone.
   (c) `pt_go` while `pt_busy` is 1 is ignored without a sign, and during set-up an access waits until set-up ends: read
   `SENS_STAT` until `pt_busy` is 0 first and again before using `pt_rdata`. (d) The magnetometer's control
   registers cannot be read back.
8. **Reading several words.** Each word is taken in one clock, but two words are not from the same clock. For a
   pair such as `BF_FROM` and `BF_TO` read twice until both agree. 16-bit counts wrap at 65,536.
9. **What clears what.** `clr_counters`: ring, `stream_ctrl` and message counters. `clr_emg`: the EMG counters, and it restarts
   `seq`. `CTRL` bit 1 does both. Link, card and sensor counters go to 0 only at reset.

## 4. Corner cases

1. All ones written to an RW register: only setting bits stick, every strobe in it pulses once.
2. 0 written to `LINK_CTRL`: reads back `00000201`.
3. A strobe bit with a changed setting in the same write.
4. Write to an RO address: `err`, no port moves, no strobe.
5. The spare addresses, first and last included (`47`, `7F`): `err` for read and write.
6. A status input that changes on every clock: the read gives one clock's value, not a mix.
7. Unused bits of an RO word read 0 whatever the neighbouring ports do.
8. Reset with every setting changed; reset in the clock of `ext_wr`.
9. A read or a write of 0 never pulses a strobe.
10. A register of `ctrl_regs` itself, or `3F` and `80`, never reaches this module.
11. Two writes of the same strobe bit in succession give two pulses.
12. After reset, before any register is written: `psram_rd_phase` is already 3 (PSRAM start-up uses it).

## 5. Testbench: `tb_rev1_regs`

### 5.1 The bench

- Real `ctrl_regs` (`EXT_EN` 1, `ID_VALUE` `1C100003`, `SPI_DIV_RESET` 3, `SPI_DIV_MIN` 1), `uart_rx` and `uart_tx` with
  `CLK_HZ` 40,000,000 and `BAUD` 5,000,000, clock period 25 ns, as in `tb_rev1_ctrl_ext.sv`. Set `frames` to a known
  value and tie the other status inputs of `ctrl_regs` to 0.
- **Do not copy the text tasks of `tb_rev1_ctrl_ext.sv`**: they use automatic tasks with output arguments and string
  methods, which `DESIGN.md` 10 and the desktop's simulator rule out. Use plain tasks and module-level
  registers: a task sends the characters of a line; an `always` process collects the reply into `reg [127:0] line`
  (shift in 8 bits per character) and counts finished lines; a function builds the expected
  `aa=vvvvvvvv`. The receiver must run beside the sender: the reply can start before the last stop bit ends.
- `drv` changes on the falling clock edge only. Random values from `$random(seed)`.
- The bench keeps a model `ex` of all 64 words of settings. `pmask` and `smask` are the two masks over all words.
- No register name or address of the map appears in the walk. Only 5.3 uses names.

### 5.2 Monitors, always on

| Check | Pass condition |
|---|---|
| `m_ack` | at every falling edge: `ext_ack` is known, and is 0 unless the clock before had `ext_wr` or `ext_rd` high |
| `m_stb_when` | a strobe port is high only in the clock right after one with `ext_wr` high, and never two clocks running |
| `m_stb_sum` | over the whole run, clocks with any strobe high = the number of accepted writes whose data had a 1 in `walk_stbmask` |
| `m_bus` | `ext_wr` and `ext_rd` pulses = the number of well-formed lines sent to `40` to `7F` |

### 5.3 Fixed expectations, written by hand

These do not come from the table, so a wrong table fails.

| Check | Pass condition |
|---|---|
| `g_count` | `WALK_N_MAPPED` 58, `WALK_N_RW` 17, `WALK_N_RO` 41, `WALK_N_STB` 7 |
| `g_reset` | five clocks after reset, before any UART character, read from `u_dut.<port>`, one check each: `psram_rd_phase` 3, `psram_fast` 0, `key_interval` 256, `codec_en` 0, `qspi_div` 6, `xfer_recs` 5, `xfer_fixed` 0, `xfer_timeout` 480,000, `sens_wd_ticks` 4,800,000, `sd_mode` 0, `status_period` 0, `link_src` 0, `link_pin_inv` 0, `spill_ticks` 96,000,000, `sd_sector_in` 2,048, `ring_ovr` 3, and 0 for `stream_en`, `bc_en`, `port_ovr_en`, `ring_ovr_en`, `sd_enable`, `sd_cd_inv`, `imu_en`, `mag_en`, `imu_clkin_en`, `imu_period`, `mag_period` |
| `g_addr` | literal lines: `R 48` gives `48=00003030`, `R 54` `54=00000605`, `R 69` `69=00493e00`, `W 54 00000000` then `R 54` gives `54=00000201`, `W 48 00000071` sets `psram_fast` 1 and `psram_rd_phase` 7 at the ports |
| `g_pt` | `W 6a 01027600`: in the one clock of `pt_go`, `pt_read` 1, `pt_dev` 0, `pt_reg` `76`, `pt_wdata` 0. Then `W 6a 01015a3c`: `pt_dev` 1, `pt_read` 0, `5a`, `3c` |
| `g_err` | `sd_err_code` driven to 11 through `drv`: `R 61` has `0b` in bits 15:8 |

The `W 6a` values follow from the map: bit 24 go, 17 read, 16 device.

### 5.4 The walk

For i = 0 to 63, address `40` + i.

| Check | Stimulus | Pass condition |
|---|---|---|
| `w_reset` | read, first thing after 5.3's `g_reset` | RW: `walk_reset`; RO: `drv & walk_romask`; else `err` |
| `w_write` | write all ones; then all zeros; then two random words | `ok` for RW, else `err` |
| `w_ports` | after each write | `(pv & pmask) === ex` over **all** words: the right port moved and no other |
| `w_which` | after each write | the strobes seen are exactly `d & walk_stbmask(i)` at word i |
| `w_once` | after each write | clocks with a strobe: 1 if that is not 0, else 0 |
| `w_same` | in the strobe's clock | `pv & pmask` already equals the new `ex` |
| `w_read` | new random `drv`, then read | RW: `ex` word i (strobe bits 0); RO: `drv & walk_romask`; else `err` |
| `w_one` | per strobe bit, twice: that bit alone, ORed with the present settings | only that bit pulses, one clock, settings unchanged |
| `ro_live` | per RO word, `drv` word i new at every falling edge | the reply equals the value at the clock edge that ends the `ext_rd` clock |

### 5.5 Old registers and reset

| Check | Pass condition |
|---|---|
| `o_regs` | `R 1f` `1f=1c100003`; `R 04` `04=00000003`, `W 04 00000000`, `R 04` `04=00000001`; `W 01 00012345` reads back; `W 02 00000063` reads back `0000000f`; `R 10` = the driven `frames`; `W 10 ...` `err`; `W 22 00000003` reads back; `R 2b` `2b=00000000` |
| `o_err` | `R 3f`, `R 80`, `R c8`, `W 48 12`, `R 4g`: `err`, and no pulse on the bus |
| `r_all` | every RW register changed, then `rst_n` low for 4 clocks: `(pv & pmask)` equals all reset values; no strobe; `R 48` gives `48=00003030` |
| `r_wr` | `W 48 ffffffff`, reset asserted so that it is sampled at E1: `RING_CTRL` ports keep their reset values, no `ext_ack` |

`ctrl_regs` and the UARTs take `!rst_n`, so `r_wr` gets no reply; do not wait for one.

### 5.6 End and manifest

`EXPECTED_CHECKS` is an expression of 64 and the `WALK_N_` constants plus the fixed cases. Each monitor adds one check at the
end. Print `ALL CHECKS PASSED` only if `errors == 0 && checks == EXPECTED_CHECKS`; otherwise `$fatal(1)`. Add a watchdog at
100 ms of simulated time. A prototype walk of this size took 20 ms simulated and 7 s of run time.

`fpga/sim/rev1/tb_rev1_regs.f`:

```
# The Rev1 register block, every register of the map over the UART
tb_rev1_regs
fpga/sim/tb_rev1_regs.sv
fpga/rtl/rev1/rev1_regs.sv
fpga/rtl/rx/ctrl_regs.sv
fpga/rtl/rx/uart_rx.sv
fpga/rtl/rx/uart_tx.sv
post: python3 tools/rev1/gen_rev1_regs.py --check
```

Run: `./fpga/sim/run_rev1_sim.sh tb_rev1_regs`.

## 6. Mutations the tests must catch

On copies in the scratch folder. State which check failed. For 1 to 12 change `rev1_regs.sv` only.

| # | Break | Should be caught by |
|---|---|---|
| 1 | `ext_ack` combinational from the strobe | `w_reset` (every read is `err`), `m_ack` |
| 2 | `ext_ack` one clock late | `w_reset` |
| 3 | A write to an RO address acknowledged | `w_write` |
| 4 | `pt_go` and `sens_init_go` swapped | `w_which` |
| 5 | A strobe held for two clocks, or stored like a setting | `m_stb_when`, `w_read` |
| 6 | Strobes one clock after the settings, or before them | `m_stb_when`, `w_same` |
| 7 | `RST_LINK_CTRL` not used, reset to 0 | `g_reset`, `w_reset` |
| 8 | `bc_err_crc` and `bc_err_frame` swapped in the RO word | `w_reset`, `w_read` |
| 9 | Minimum of `qspi_div` left out | `g_addr`, `w_ports` |
| 10 | `rng_from` and `rng_to` ports swapped | `w_ports` |
| 11 | A strobe that also fires on `ext_rd` | `m_stb_when`, `w_once` |
| 12 | Status registered once before the multiplexer | `ro_live` |
| 13 | One register's write missing from the reset branch | `r_all` |
| 14 | In the **table**: reset of `psram_rd_phase` 2, files regenerated | `g_reset` |
| 15 | In the **table**: a register removed, files regenerated, port removed too | `g_count` |
| 16 | One character changed by hand in `REGISTERS.md`, in the map file, in the walk file | post step |
| 17 | A port of `rev1_regs.sv` narrowed by one bit, or an extra port | post step (port check) |

## 7. Calls made

`DESIGN.md` silent or unclear; decided here:

1. **One `stream_en`** drives both `stream_ctrl.enable` and `link_tx.enable`; the message receiver has its own `bc_en`. Two
   enables for one path could only disagree.
2. **No start or stop strobes.** No module has a free input for one: sessions and readers are started by
   `stream_ctrl`, which follows the levels `sd_mode` and `stream_en`. The strobes are the seven in the map.
3. **Two clears.** Clearing EMG also restarts `seq` and forces a keyframe, which a user who only wants fresh ring
   counters does not want in mid-recording. `CTRL` bit 1 is to do both, as on version 2.
4. **`xfer_timeout` resets to 480,000 ticks (5 ms).** Five samples at 2 kS/s span 192,000 ticks and at 1 kS/s
   384,000, so normal transfers fill before it.
5. **`spill_ticks` resets to 96,000,000 (1 s)**: long against the ready line's blinking, short against the 59 s the ring holds at
   568 kB/s.
6. **Minimums**: `xfer_recs` 1, because 0 has no meaning; `qspi_div` 2 (24 MHz), the default of `qspi_master.sv` and the fastest value
   this project has a figure for. `link_tx` does not have to handle less.
7. **`ring_ovr` resets to 3**, so that switching the override on by itself does not leave the ring without a chip.
   **`sd_sector_in` resets to 2,048**, the writer's own start.
8. **Ten counters are cut to their low 16 bits** so that 64 addresses suffice and each group keeps a spare: two of `backchan_rx`
   (`5D`), two of `sens_reader` (`6E`) and the six `n_` counters of `stream_ctrl` (`7C` to `7E`). They count rare events. Byte counts,
   record counts and offsets keep 32 bits.
9. **The codec switch is `EMG_CTRL` bit 0**, not `MODE` bit 1 of register `03`. `MODE` bit 1 has no effect on Rev1, so an old host tool cannot
   turn on a format it does not know.
10. **`link_pin` and `link_busy`** share a word with `active_port`. The other link levels are in the state word.
11. **Status is not registered on the way in.** It is already in flip-flops of this clock domain, and a copy would cost about 1230
    more.
12. **`--check` also covers the walk file and the port list**, which the package text does not ask for.
13. **Settings are not guarded against changes at a bad moment** (PSRAM speed while running, for example). `REGISTERS.md` says what
    to stop first.

For the owner of `DESIGN.md` (believed wrong or missing):

1. **5.4 gives no reset value for `xfer_timeout` and no lower limit for `qspi_div` and `xfer_recs`; 5.7 none for `spill_ticks`** (calls 4 to 6).
2. **7: does the version-2 datagram path survive in `rev1_core`?** "After reset the board behaves like the version-2 receiver" holds for
   registers `00` to `2B`, sampling and diagnostics. But with `stream_en` 0 nothing is sent, unless the old path stays. If it goes, 7
   should say what `FRAMES`, `DGRAMS`, `FIFO_HIGH`, `OVERRUNS` and `STALLS` (`10` to `14`) count on Rev1, and what `CAPS` shows as `QSPI_DIV`.
3. **7: `MODE` bit 1** ("codec enable" in `CONTRACTS.md`) needs a sentence for Rev1 (call 9), and so does the reach of
   `clear_counters` (call 3).
4. **5.4, 5.5, 5.6: `link_tx`, `sd_spi_writer` and `sens_reader` have no `clear` input**, so their counters go to 0 only at reset. For
   `max_busy_ticks`, a maximum, that is a real nuisance on the bench.
5. **5.2: PSRAM start-up cannot be run again without the button.** After a failed start-up the host cannot try another `rd_phase`. A
   restart input on `psram_qpi` and `ring_top` would fix it; a register alone cannot. `CORE_CTRL` has free bits.
6. **5.3: nothing says who drives `ring_top.stopped`**, or whether running sensors and TIME or STATUS records count as "streaming".
7. **7: the range `40` to `7F` is nearly full** (6 spare). `2C` to `3F` are free but belong to `ctrl_regs`.
8. **5.5: `init_go` and `sess_start` are ignored without a sign** when they come at a bad moment; the same for `pt_go` in 5.6. The host has to poll.

## 8. What was tried while writing this brief

A throwaway generator with the table of 3.1 made the constants, a walk file with the instance, and a module of the shape in 3.3. In Icarus
13 with the real `ctrl_regs`, `uart_rx` and `uart_tx` it passed a shortened walk: reset values, four writes per address, port values,
which strobe and for how many clocks, read-back, spare addresses, and three old registers (1,349 checks). A copy with mutations 4
and 7 in it failed 25 of them. **Not tried:** `--check`, the port check, `REGISTERS.md`, `ro_live`, the reset cases, the other
mutations. Nothing was synthesised, so depth and size are estimates. The ports of `link_tx` come from the agreed list
only: compare them again when its code exists.
