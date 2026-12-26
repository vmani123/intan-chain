# M7B brief: `rev1_core`, the final board top, the end-to-end test

## 1. Purpose

`rev1_core` joins every finished Rev1 module into one block at 96 MHz with
single-ended ports and no vendor cells. The board top then holds only clock,
reset, pads, port select and lamps. The end-to-end bench runs the core against
models of every outside device, and a Python checker proves that each record
arrives whole, in order and with the right contents.

`rev1_core` holds almost no logic of its own. The danger is wiring: a swapped
pair of 32-bit nets compiles without a word. Sections 3.3 to 3.6 give every
connection that is not "same name to same name".

Sources: `DESIGN.md` 2 to 8 and 10; `REGISTERS.md`; `briefs/M7A.md` 3.4;
`briefs/M6B.md` 3; `briefs/M4.md`; `status/mac.md` "Desktop takes M5";
`CONTRACTS.md` 5 and 6; and the port lists in the code, which win over all of
these. `link_tx.sv` and `esp_hd_model.sv` **exist** (commit 03132c4): build
against the real files, not against the list in the status file.

**What was tried before this brief was written.** A throwaway core with the
wiring of section 3 was compiled against every real module (no width or port
warnings from Icarus 13 with `-Wall`) and run against all models in seven short
scenarios. The same core in the board top passed 71 of the 72 checks of
`tb_rev1_top` with only the changes of 5.5; the last one is explained there.
"Measured" and "trial" below mean numbers from those runs. They were one run
each with one seed, and the prototype is not in the repository; they show that
the wiring works, and do not replace the bench.

**What was not tried.** The prototype differed from section 3 in two places:
`stopped` was `!run && !stream_en && !src_busy`, and STALLS counted without looking at
`link_busy`. The raw-to-codec-and-back sequence of scenario 1, a spill caused by the
ready line (the trial used LINK 0), the register walk, the port override, the overrun and
clear steps, and every new check of 5.5 are planned but have not been run. The ring files
(`ring_*.sv`) were still with their author when the trials ran: run your benches again if
they change.

## 2. Files

| File | What |
|---|---|
| `docs/rev1/briefs/M7B.md` | this brief (brief stage only) |
| `fpga/rtl/rev1/rev1_core.sv` | new |
| `fpga/boards/hdemg_rev1_top.sv` | change: block 2 only, one parameter, the header text |
| `fpga/sim/tb_rev1_core.sv` | new; more files `tb_rev1_core_*.sv` if split |
| `fpga/sim/tb_rev1_top.sv` | change (5.5) |
| `fpga/sim/tb_rev1_core_wiring.sv` | new: every connection inside the core (5.7) |
| `fpga/sim/rev1/tb_rev1_core*.f` | new, eight manifests (5.4, 5.7) |
| `fpga/sim/rev1/tb_rev1_top.f` | change (5.5) |
| `tools/rev1/check_e2e.py` | new, standard library |
| `tools/rev1/gen_rev1_regs.py`, its three generated files, `fpga/rtl/rev1/rev1_regs.sv` | additive changes only, and only if needed. **This brief needs none.** If you do change them, rerun `tb_rev1_regs` |

### Ground rules (binding)

- Work in the repository working copy you were given. Run every command from that directory. Never cd to any other checkout of this repository.
- Do not run any git command that changes anything (no add, commit, stash, checkout, restore, reset, clean, pull, push). "git status" and "git diff" are fine. The coordinator commits.
- Create or edit only the files listed under "Your files" (the table above). Other agents are editing other files in this same directory at the same time. If you think a file outside your list must change, do not change it: say so in your final answer.
- Never touch anything under esp/ or host/, nor CONTRACTS.md, docs/rev1/DESIGN.md, HANDOFF.md, PLAN.md, BOARD.md, docs/rev1/datasheets/, docs/rev1/status/.
- No network, no downloads, no connections to other machines.
- Scratch files (experiments, mutated copies, logs) go in the scratch folder you were given, never in the repository.
- Simulator: Icarus Verilog 13 (iverilog -g2012). Run only your own testbenches: ./fpga/sim/run_rev1_sim.sh <manifest name> [<manifest name> ...] . Do not run ./fpga/sim/run_sim.sh unless your package says so: it compiles files other agents are editing.
- **This package says so, in one form only:** also run `REV1_SKIP=1 ./fpga/sim/run_sim.sh` (the eight old testbenches must still pass; `rx_top` and its files are not edited), and every existing Rev1 manifest whose files you touched.
- Python: python3 (3.14). Anything committed uses the standard library only.
- RTL and bench rules are DESIGN.md section 10: SystemVerilog that both Icarus 13 and Vivado accept (no interfaces, structs, packages, classes, unpacked array ports; flatten vectors); `default_nettype none` at the top, `wire` at the bottom; one 96 MHz clock, synchronous active-low `rst_n`; no latches; block RAM with registered read (see dgram_mem.sv); no vendor cells outside fpga/boards/; a header comment saying what the module is for and why it is shaped that way; every testbench self-checking, prints ALL CHECKS PASSED only when every check ran and passed, otherwise a non-zero exit; one manifest per bench at fpga/sim/rev1/<testbench name>.f.
- The other session simulates with Icarus 12 and with Vivado's simulator, so keep testbenches plain: use $random(seed) with an integer seed variable, never $urandom(seed) or $urandom_range ...; no automatic tasks with output arguments where a plain task will do; no SystemVerilog classes, queues, associative arrays or string methods.
- Helper modules (a FIFO, a counter) go inside your own files with your package's prefix in the module name (`core_`, `e2e_`). Do not create shared helper files.
- Files of finished packages that you only use (for example psram_qpi.sv, psram_model.sv, rec_mux.sv, crc32_byte.sv, tools/rev1/record.py, tools/rev1/codec_ref.py) are read-only for you unless your list says otherwise.
- Write comments and documents in plain, short English. No personal names or machine paths in committed files. (This brief quotes paths because the rules do; the code must not.)
- Report honestly: what was run, what passed, what was not done. Do not say a test passed unless you ran it and the runner printed PASS for it.

## 3. `rev1_core`

### 3.1 Parameters and ports

```systemverilog
module rev1_core #(
    parameter int CLK_HZ         = 96_000_000,
    parameter int BAUD           = 115_200,       // debug UART
    parameter int BC_BAUD        = 115_200,       // back channel; CLK_HZ/BC_BAUD must be >= 32
    parameter int BC_GAP_CLKS    = CLK_HZ / 50,   // backchan_rx.GAP_CLKS
    parameter int N_CH           = 128,
    parameter bit HAS_EMU        = 1'b0,          // the top has on-chip emulators: CAPS bit 8, MODE bit 3
    // Only a testbench changes the ones below.
    parameter int CHIP_AW        = 24,            // bytes per PSRAM chip = 2**CHIP_AW
    parameter int RING_IDX_SHIFT = 16,            // ring_top.IDX_SHIFT
    parameter int RING_GUARD     = 8192,          // ring_top.GUARD
    parameter int PSRAM_WAIT_PU  = 19200,         // psram_qpi.WAIT_PU_CLKS
    parameter int PSRAM_WAIT_RST = 19200,         // psram_qpi.WAIT_RST_CLKS
    parameter int SC_CLK_HZ      = CLK_HZ,        // stream_ctrl.CLK_HZ (wall clock only)
    parameter int SC_TAIL_CLKS   = 192_000,       // stream_ctrl.TAIL_CLKS
    parameter int SD_MS_HZ       = CLK_HZ,        // sd_spi_writer.CLK_HZ (only scales its millisecond limits)
    parameter int SD_INIT_DIV    = 120,           // sd_spi_writer.INIT_DIV
    parameter int SD_FAST_DIV    = 4,             // sd_spi_writer.FAST_DIV
    parameter int SENS_US_DIV    = CLK_HZ / 1_000_000   // sens_reader.US_DIV
) (
    input  wire        clk,            // 96 MHz
    input  wire        rst_n,          // synchronous, active low

    // debug UART
    input  wire        uart_rx_i,      // asynchronous; synchronised in uart_rx
    output wire        uart_tx_o,

    // headstage SPI, before port_sel
    output wire        spi_cs_n,
    output wire        spi_sclk,
    output wire        spi_mosi,
    input  wire        miso0,          // chip 0, timed from our own sclk
    input  wire        miso1,          // chip 1
    output wire        port_ovr_en,    // to port_sel.ovr_en
    output wire [1:0]  port_ovr,       // to port_sel.ovr_port
    input  wire [1:0]  active_port,    // from port_sel

    // ESP link
    output wire        qspi_sclk,
    output wire        qspi_cs_n,
    output wire [3:0]  qspi_dq_out,
    output wire        qspi_dq_oe,     // 1 = drive all four
    input  wire        esp_ready,      // asynchronous; see 3.5
    input  wire [3:1]  sdio_d,         // asynchronous. [1] back channel, [2] link level, [3] spare

    // PSRAM, one bus, two chip selects
    output wire        buf_sclk,
    output wire [1:0]  buf_cs_n,
    output wire [3:0]  buf_dq_out,
    output wire        buf_dq_oe,      // 1 = drive all four
    input  wire [3:0]  buf_dq_in,      // timed from our own clock

    // card, SPI mode
    output wire        sd_sclk,
    output wire        sd_mosi,
    output wire        sd_cs_n,
    output wire        sd_oe,          // 1 = the top may drive sd_mosi and sd_cs_n (= sd_enable)
    input  wire        sd_miso,        // timed from our own clock
    input  wire        sd_cd_n,        // asynchronous, as on the pin; polarity applied here

    // sensors
    output wire        sens_sclk,
    output wire        sens_mosi,
    output wire        imu_cs_n,
    output wire        mag_cs_n,
    input  wire        imu_miso,
    input  wire        mag_miso,
    input  wire        imu_int1,       // asynchronous; synchronised in sens_reader
    input  wire        mag_int,        // asynchronous; synchronised in sens_reader
    output wire        imu_sync_o,
    output wire        imu_sync_oe,    // 1 = drive

    // lamps and the emulator switch
    output wire        run_o,          // CTRL.run
    output wire        link_fail,      // headstage link check failing; always 0 in pattern mode
    output wire        xfer_pulse,     // one clock per finished ESP transfer
    output wire [31:0] mode_o          // MODE; the top uses bit 3 with WITH_EMU
);
```

Every output comes from a flip-flop in its source module except `link_fail`
(`!mode[2] && !link_good`) and the register-driven levels. Nothing goes to a pad
from here without the top's pad flip-flop.

**Reset copies.** `rst_n` does not fan out to every flip-flop. The core registers it once
per large block (front, registers and UARTs, EMG path, sensors, ring and PSRAM, link,
stream_ctrl and back channel, card), each copy marked `DONT_TOUCH`. All blocks take and
leave reset on the same edge, one clock after `rst_n`.

Reset (`rst_n` low for one clock or more): `qspi_cs_n`, `buf_cs_n`, `sd_cs_n`, `imu_cs_n`, `mag_cs_n`,
`spi_cs_n`, `sens_sclk`, `uart_tx_o` high; `qspi_dq_oe`, `buf_dq_oe`, `sd_oe`,
`imu_sync_oe`, `run_o`, `xfer_pulse`, `port_ovr_en` low; both SPI clocks, the PSRAM clock
and the card clock low.

### 3.2 The front part, copied from `rx_top.sv`

Copy these blocks from `fpga/rtl/rx/rx_top.sv` (do not edit that file), keeping
its names and comments where they still hold: time base (`tick`), control
interface, `uart_rx`, `ctrl_regs`, `uart_tx`, sources (`spi_master`, `diag_mem`,
`diag_done_f`/`diag_rejected`, `pattern_gen`, the source multiplexer), link check,
MISO monitor. Changes:

| Where | Change |
|---|---|
| `ctrl_regs` | `ID_VALUE 32'h1C10_0003`, `SPI_DIV_RESET 3`, `SPI_DIV_MIN 1`, `EXT_EN 1'b1`; connect the six `ext_*` ports to `rev1_regs` |
| `spi_master` | `CS_HOLD 2` |
| `caps` | `{8'd0, 8'(CAP_TAPS), 7'd0, HAS_EMU, qspi_div}`: the live setting, not a parameter |
| `flags_w` | goes; `emg_stage.flag_realistic = mode[0]`, `flag_codec = 1'b0`. MODE bit 1 has no effect on Rev1 |
| sample timer | the busy test is `!src_busy` alone (no frame builder). Otherwise unchanged |
| removed | `frame_builder`, `dgram_mem`, `slot_fifo`, `qspi_master`, the `led` output |

`rx_top` has no reset or synchroniser of its own that the core would miss:
`ctrl_regs` and the two UARTs take `rst = ~rst_n`.

Sample timer, clock by clock (unchanged from `rx_top`):

```
clock            0      1      2 ...
tmr+1>=period    1      0
tmr              P-1    0      1
start            0      1      0        only if !src_busy at clock 0, else ov_reg + 1
```

`run` low holds `tmr` at 0, so the first `start` comes `sample_period` clocks
after `run` rises. One headstage sweep takes 2,940 x (SPI_DIV + 1) + 2 clocks:
5,882 at SPI_DIV 1, 11,762 at SPI_DIV 3 (the reset value).

**Version-2 counters** (registers `10` to `14`). Their old sources are gone. On
Rev1:

| Reg | Name | Rev1 meaning | Cleared by CTRL bit 1 |
|---|---|---|---|
| `10` | FRAMES | `rec_mux.emg_seq`: EMG records since the last `seq` restart | yes, through `emg_stage.seq_clr` |
| `11` | DGRAMS | transfers finished: a core counter on `xfer_pulse` | yes |
| `12` | FIFO_HIGH | 0 | - |
| `13` | OVERRUNS | `ov_reg` (sample due while the source was busy) + `emg_overruns` | yes, both parts |
| `14` | STALLS | clocks with `link_en && link_busy && !esp_ready_s`: something to send, link wanted, ESP not ready | yes |

The last two are core registers, 32 bits, wrapping.

### 3.3 The record path

```
src_* --> emg_stage(fast_codec) --+
          sens_reader ------------+--> rec_mux --prs_*--> ring_top
          stream_ctrl TIME -------+               \-----> link_tx
          stream_ctrl STATUS -----+
ring_top reader A --> link_tx.bf_*        ring_top reader B --> sd_spi_writer.d_*
```

`rec_mux` with `NSRC 4`. The packed vectors are `{STATUS, TIME, SENSOR, EMG}`,
so per source `s` (0 = EMG, 1 = SENSOR, 2 = TIME, 3 = STATUS):

| Vector | Bits of source `s` |
|---|---|
| `s_req`, `s_gnt`, `s_valid`, `s_ready` | `[s]` |
| `s_type`, `s_flags`, `s_data` | `[8*s +: 8]` |
| `s_nch` | `[16*s +: 16]` |
| `s_tcap` | `[32*s +: 32]` |
| `s_plen` | `[9*s +: 9]` |

`rec_mux.seq_clr` comes only from `emg_stage.seq_clr`. `rec_mux.emg_seq` goes to
`stream_ctrl.emg_seq`, `rev1_regs.emg_seq` and FRAMES.

The push stream `prs_valid, prs_data, prs_sop, prs_eop, prs_len, prs_off` fans out
to `ring_top` and `link_tx` with no register between and no ready.

### 3.4 Connections that are not name to name

| To | From | Why |
|---|---|---|
| `ring_top.stopped` | a register: `!run && !stream_en && !imu_en && !mag_en` | an override empties the ring, so nothing may be producing records. `ring_top` itself also waits for both readers |
| `ring_top.rda_follow`, `rdb_follow`, `rdb_to` | `1'b0`, `1'b1`, `32'd0` | A runs a range, B follows the stream |
| `ring_top.rdb_ready` | `sd_d_ready \|\| sd_drain` | a dead card session must not hold reader B |
| `sd_spi_writer.d_valid` | `rdb_valid && !sd_drain` | same |
| `sd_spi_writer.sess_start`, `sess_stop`, `sess_s0_off`, `sess_unix_s` | `stream_ctrl` | |
| `sd_spi_writer.enable`, `stream_ctrl.sd_enable`, `sd_oe` | `rev1_regs.sd_enable` | |
| `sd_spi_writer.init_go`, `sector_load`, `sector_in` | `rev1_regs.sd_init_go`, `sd_sector_load`, `sd_sector_in` | |
| `sd_spi_writer.sd_cd_n` | `sd_cd_n ^ sd_cd_inv` | that module wants low = present |
| `stream_ctrl.sd_init_ok`, `sd_busy`, `sd_err`, `sd_sector`, `card_present`, `sess_open` | `sd_spi_writer.init_ok`, `busy`, `err_code`, `next_sector`, `card_present`, `sess_open` | |
| `link_tx.enable`, `stream_ctrl.enable` | `stream_en` | |
| `link_tx.link_en` | `stream_ctrl.link_en` | |
| **`stream_ctrl.live_drop`** | **`link_tx.live_drop && stream_en`** | see below |
| `link_tx.bf_valid, bf_data, bf_sop, bf_eop, bf_len`; `ring_top.rda_ready` | `ring_top.rda_valid, rda_data, rda_sop, rda_eop, rda_len`; `link_tx.bf_ready` | |
| `stream_ctrl.ack_msg_off` | `backchan_rx.ack_off` | `stream_ctrl.ack_off` is an output with the same name: do not cross them |
| `rev1_regs.ack_off` | `stream_ctrl.ack_off` | |
| `backchan_rx.enable`, `rx` | `bc_en`, `sdio_d[1]` | |
| `ring_top.clear`, `stream_ctrl.clear`, `backchan_rx.clear` | `clr_counters \|\| clear_stb` | `clear_stb` is CTRL bit 1 |
| `emg_stage.clear` | `clr_emg \|\| clear_stb` | |
| `sens_reader.init_go`, `wd_ticks` | `sens_init_go`, `sens_wd_ticks` | |
| `rev1_regs.sens_init_done`, `sens_overruns`, `sens_timeouts` | `sens_reader.init_done`, `overruns[15:0]`, `timeouts[15:0]` | |
| `rev1_regs.psram_id0`, `psram_id1` | `chip_id[23:0]`, `chip_id[47:24]` | |
| `rev1_regs.bc_err_crc`, `bc_err_frame`, `n_ranges`, `n_ignored`, `n_clipped`, `n_replaced`, `n_sess`, `n_sess_err` | bits `[15:0]` of the 32-bit counters. Slice in the port map, or the tools warn | |
| `rev1_regs.sc_state` | `stream_ctrl.state` | |
| `rev1_regs.link_busy` | `link_tx.busy` | |

Everything else is wired by equal name. `ring_top`'s memory port (`b_*`) goes to
`psram_qpi` (`req, we, chip, addr[CHIP_AW-1:0], len[6:0], gnt, wdata, wpop, rdata,
rvalid, done`), and `psram_qpi.init_done, chip_ok, chip_id` to `ring_top` and
`rev1_regs`. Leave open: `ring_drop`, `ring_drop_off`, `ring_drop_len`, the
`rdb_skip*` ports, `rdb_sop/eop/len`, `bf_pending`, `q_pending`.

**Why `live_drop` is gated.** With `enable` low `link_fifo` refuses *every* record
and reports each as a drop, and `stream_ctrl` takes drops even with `enable` low.
Ungated, a board that sampled for a minute before the host set `stream_en` would
start by sending up to 32 MB of old records. With the gate, streaming begins at
the moment it is enabled. Two results to know: `LIVE_DROPS` (`59`) still counts the
refusals made while streaming was off; and a drop report comes one or two clocks
after the refusal, so the one record that meets the rising edge of `stream_en` may be
backfilled. Both are harmless; the bench must allow for both.

### 3.5 Asynchronous inputs: one synchroniser each

| Input | Synchronised in |
|---|---|
| `uart_rx_i` | `uart_rx` |
| `esp_ready` | `link_shift` (inside `link_tx`) for the link. `stream_ctrl` needs a synchronised level and `link_tx` does not give one out, so the core has a second two-flop chain, reset 0, for `stream_ctrl.esp_ready` and STALLS. The two copies may differ by a clock. No decision uses both, so that is harmless |
| `sdio_d[1]` | `backchan_rx` |
| `sdio_d[2]` | the core: two flops, reset 1 (pin high = link down); to `stream_ctrl.link_pin` and `rev1_regs.link_pin` |
| `sdio_d[3]` | not used |
| `sd_cd_n` | `sd_spi_writer`, after the exclusive-or with the static `sd_cd_inv` |
| `imu_int1`, `mag_int` | `sens_reader` |
| `miso0`, `miso1` | data path: not synchronised, sampled by `miso_phase_select`. The MISO monitor has its own two flops, as in `rx_top` |
| `buf_dq_in`, `sd_miso`, `imu_miso`, `mag_miso` | not synchronised: answers to our own clock |
| `conn_sel` | `port_sel` (top) |

Core synchroniser flops carry `(* ASYNC_REG = "TRUE" *)`.

### 3.6 Memories

The core has none of its own. The block RAMs are inside `diag_mem`, `emg_stage`,
`fast_codec`, `ring_wr`, `ring_rd`, `link_fifo`, `link_asm`, `sd_spi_writer`; do not
wrap or re-register them.

### 3.7 What reset gives, and what the host writes

From `REGISTERS.md`. After reset, with nothing written to `40` to `7F`:

- `CORE_CTRL` 0: `stream_en` 0, so `link_tx` takes nothing and **no transfer reaches
  the ESP**; the data lines are held low while the ESP is ready and released while it
  is not. The back channel is ignored.
- `CTRL.run` works as before: the board samples, link check, MISO monitor and
  diagnostics answer in `10` to `2B`, FRAMES counts.
- The PSRAM starts by itself (24 MHz, read phase 3). Once `RING_STAT` bit 0 is 1 every
  record goes into the ring, streaming or not.
- Codec off, `key_interval` 256. `LINK_CTRL` `0605`: 5 records per transfer, 8 MHz.
  `XFER_TIMEOUT` 480,000 ticks (5 ms).
- Card off with its pins released, sensors not started, `imu_sync` released,
  `STATUS_PERIOD` 0, `link_src` 0 (always up), `sd_mode` 0.

| Goal | Writes, in order |
|---|---|
| live streaming | settings first; `W 40 00000001` (`00000003` to hear the ESP as well); `W 00 00000001` |
| lowest delay | `W 54 00000601` before starting |
| codec | `W 41 01000001`, at any time; it acts at a sample boundary |
| sensors | `W 66 00000103`; read `6B` until bit 26 is 1 |
| card | if needed `W 5F 00000002` and wait 1 ms; `R 61` bit 0; `W 5F 00000101`; read `61` until bit 1 is 1; optionally `W 60 <sector>`, `W 5F 00000201`; then `W 70 00000010` (record all) or `00000020` (spill). Sessions open only while `stream_en` is 1 |
| port override | `CORE_CTRL` bit 4 and bits 6:5 with the other bits, e.g. `W 40 00000051` = streaming, port C |

### 3.8 The board top

Change only this:

1. Replace everything between the "INTERIM CORE" and "END OF INTERIM CORE" banners
   (the banners too) with one `rev1_core #(.BAUD(BAUD), .HAS_EMU(WITH_EMU)) u_core` and the
   card assigns below. The interim `rdy_s`/`hold` logic goes: `link_tx` drives the lines by
   the same rule.
2. Remove the parameter `QSPI_DIV`: a register sets the speed. No script passes it.
3. Header text: block 2 is `rev1_core` and permanent; drop the words "interim core"
   from the PAD REGISTERS note (the `DONT_TOUCH` reason still holds for `pad_sd_cmd_i`,
   `pad_sd_dat_i[3:1]`, `pad_sd_dat[2:0]`, `pad_sdio_d[3]`).

Keep every `core_*` net name: the bench reads them by name. The two reset synchronisers
(`rst_sync`, and `rst192_sync` with `WITH_EMU`) carry `ASYNC_REG`.

```systemverilog
    wire core_sd_oe;
    // u_core: .sd_sclk(core_sd_clk), .sd_mosi(core_sd_cmd_out), .sd_cs_n(core_sd_dat_out[3]),
    //         .sd_oe(core_sd_oe), .sd_miso(core_sd_dat_in[0]), .sd_cd_n(core_sd_cd_n), .xfer_pulse()
    assign core_sd_cmd_oe       = core_sd_oe;
    assign core_sd_dat_out[2:0] = 3'b000;
    assign core_sd_dat_oe       = {core_sd_oe, 3'b000};   // dat[2:0] are never driven
```

`imu_sync`, `sdio_d` and the PSRAM lines go straight to their existing nets.
`pad_buf_dq_t` and `pad_qspi_dq_t` stay one flip-flop per bit. Every pad flip-flop stays
its own register with nothing between it and the buffer; blocks 1, 3 and 4 do not change.
The transfer lamp keeps using `!core_qspi_cs_n` (block 4 is permanent), so `xfer_pulse` is
open in the top; the bench uses it.

When the card is off its lines are released and the board's pull-ups hold chip select
high. `sd_enable` rises and the pads turn on one clock later with chip select high and the
clock low.

## 4. Corner cases

1. **Streaming enabled long after sampling began**: the first record sent is new, no
   backfill starts (3.4).
2. **Streaming disabled while records are inside `link_tx`**: they stay and go out first
   when it is enabled again, with their old `t_cap`.
3. **Outage**: `link_tx` holds 2,048 bytes in its FIFO and up to four transfers. Those go
   out live when the ESP returns; only later records drop. An outage shorter than that
   (about 27 raw records) causes no drop and no backfill.
4. **Outage longer than the ring**: the oldest part is lost; `BACKFILL_LOST` (`7B`) counts
   it in bytes.
5. **No PSRAM fitted**: `RING_STAT` bit 0 stays 0, live streaming must still work.
6. **`xfer_timeout` 0**: part-filled transfers wait for ever (used by the top's bench).
7. **ACK or RANGE start inside a record**: the reader skips to its next index entry and
   counts it as lost. In a trial an ACK 668 bytes before the next index entry made the
   card session start 668 bytes late and `RDB_LOST` read 668. Benches must use real record
   offsets for `from` and ACK.
8. **Sensors keep producing after `run` is cleared**, so the stream does not end there.
9. **CTRL bit 1** restarts `seq` and the counters but not the offsets, the `pattern_gen`
   state or the emulator's position.
10. **Rates.** One raw record is 71 us on the link at 8 MHz, 83 us from capture to the end
    of its transfer. At 24 MHz the PSRAM needs about 2,640 clocks to write one and 2,864 to read
    one. The card at 12 MHz takes less than 1.5 MB/s. Raw data at the shortest sample period
    fits none of the ESP link at 8 MHz, or the PSRAM with both readers. The scenarios below use
    rates that fit.

## 5. Test plan

### 5.1 The bench `tb_rev1_core.sv`

One bench, one integer parameter `SCEN` (0 to 6), one manifest per value. Everything that
costs time is off unless the scenario needs it: in the trials the free-running 192 MHz
emulator clock was a fifth of the run time, so gate it with `SCEN`.

**Clocks.** `clk192` half period 2.605 ns; `clk` toggles on each rising edge of it (or
half period 5.21 ns when `clk192` is off). That is 95.97 MHz. Do not use 5.208 ns: the card
model then rightly complains of more than 400 kHz in start-up.

**DUT parameters**, all used in the trials: `BAUD 6_000_000`, `BC_BAUD 3_000_000`,
`CHIP_AW 14`, `RING_IDX_SHIFT 10`, `RING_GUARD 512` (a 32 kB ring with two chips),
`PSRAM_WAIT_PU 2000`, `PSRAM_WAIT_RST 500`, `SC_CLK_HZ 96_000`, `SC_TAIL_CLKS 20_000`,
`SD_MS_HZ 960_000`, `SD_FAST_DIV 2`, `SENS_US_DIV 4`. `SD_INIT_DIV` stays 120.
`ring_top` requires `2*GUARD + 2**(IDX_SHIFT+1) <= 2**(CHIP_AW-1)`.

**Around the DUT.** One flip-flop on every pad signal in each direction, as in the top.

| Part | Instance |
|---|---|
| headstage | two `rhd2164_emulator` on `clk192`, memory files as in `tb_rev1_top.sv`, MISO registered once at 192 MHz; `PHASE_SELECT` 2 at SPI_DIV 3 (trial: 40 samples right) |
| PSRAM | two `psram_model #(.MEM_AW(14), .T_PU_NS(15000.0))`, `other_ce_n` crossed, `pullup` on the four lines |
| ESP | `esp_hd_model`, `OUTFILE` `tb_rev1_core_<SCEN>.xfer`, `TCLK 10.42`, `tick` from `dut.tick`, `dq` a real tri-state net; ready under bench control through `hold_low`. Reuse it: do not write another |
| card | `sd_card_model #(.NSECT(1024))`, output with a pull-up |
| sensors | `icm42688_model` and `mmc5983_model`, `TSCALE 4.0/96.0`, set `armed`, `speedup` 4 and 25 after reset as `tb_rev1_sens.sv` does |
| host | UART text protocol: `W aa dddddddd`, `R aa`; every write must answer `ok` |
| ESP messages | a byte sender at `BC_BAUD` and a frame task with CRC-16 as in `backchan.py`; check its CRC first against `LINK 0` = `C3 04 01 00 6D 23` |

**Files written** to `+outdir`, names starting `tb_rev1_core_<SCEN>`:

- `.xfer` by the ESP model (format in its header).
- `.card`: the whole card store, bytes, at the end (scenarios 4 and 5).
- `.ev`: text, one event per line, in time order. Numbers are decimal except register
  values. Every tick is `dut.tick` when the bench acted.

```
SCEN n
RUN tick 0|1         STREAM tick 0|1 hex  CODEC tick 0|1      KEY n
MARK tick name       (latency phases)     HOLD tick 0|1       (ready held low / let go)
                     (hex: WR_DONE_OFF read just before the write)
ACK tick off         RANGE tick from to   TIME tick unix ms   LINK tick 0|1
SENS imu_n mag_n     samples the two models served (their rq_n)
CARDSTOP hex         WR_DONE_OFF read just before stream_en is cleared
REG aa hhhhhhhh      final read of a register over the UART
END
```

A missing `END` is an error for the checker.

**The end of every scenario**: clear `run`; `W 72 0`, `W 66 0`; let ready be free; poll
`CORE_STAT` bit 5 (`link_busy`) and `RING_STAT` bit 20 (`rda_busy`) until both are 0 on three
reads in a row and `WR_DONE_OFF` has not moved; read the registers for `REG` (`10 11 13 14 16
17 18 43 44 46 4C 4D 4E 50 52 56 57 58 59 5A 5B 5C 5D 61 62 6C 6D 6E 75 76 7B 7C 7D 7E`);
then clear `stream_en` and, with a card, wait for `SD_STAT` bit 4 to fall.

**Checks the bench makes itself**, in every scenario:

| Name | Pass condition |
|---|---|
| `alive` | `1F` reads `1C100003`; `RING_STAT` reads `0000F0FB` after start-up |
| `quiet` | from reset until `W 40` with bit 0: no edge on `qspi_cs_n`. In scenario 0 `run` is set for part of that time |
| `models` | `errors` of the ESP, card, IMU and magnetometer models 0, all `n_err_*` of both PSRAM models 0 |
| `writes` | every UART write answered `ok` |
| `drained` | the end sequence finished inside its time limit |
| `overruns` | at the end `13`, `43`, `6E`, `5D` read 0 |
| `pulses` | the count of `xfer_pulse` equals `XFERS_SENT` and the model's `done_count` |

The bench counts its checks against an expected number per scenario, prints
`ALL CHECKS PASSED` only then, ends with `$finish`, or with `$fatal(1)` on any error or on a
time limit in simulated time.

### 5.2 Scenarios

Pattern data means MODE 5 (pattern, realistic) unless stated. Times are simulated.

| SCEN, manifest | Covers | Stimulus |
|---|---|---|
| 0 `tb_rev1_core_raw` | (a) (i) (j) | Emulators on, `PHASE_SELECT 2`, SPI_DIV 3, period 12,000, `LINK_CTRL 0305`, ESP ready with random gaps. 40 samples. Before streaming is enabled: the register walk (5.3 `regs`); `run` for 500 us at period 6,000, shorter than the sweep, so `13` must count (`overdue`); stop, wait 200 us, `W 00 2`, and `10` and `13` must read 0 (`cleared`). After it `W 40` with each of the four override values |
| 1 `tb_rev1_core_codec` | (b) | Period 12,000, `LINK_CTRL 0205`, `XFER_TIMEOUT` 96,000. 12 samples raw, codec on in mid-stream with `key_interval` 8 for 30, off for 6, on again for 12 |
| 2 `tb_rev1_core_outage` | (c) | Raw, period 6,000, `LINK_CTRL 0205`, timeout 96,000. 1 ms, ready low 4.5 ms, ready 6 ms, stop. Trial: 184 records, 47 dropped live and all backfilled, nothing missing |
| 3 `tb_rev1_core_loss` | (d) | As 2 with 14 ms low. Trial: 336 records, 27,832 bytes missing, `BACKFILL_LOST` 6CB8 = 27,832 |
| 4 `tb_rev1_core_card` | (f) (h) | Card and both sensors started first. `sd_mode` 1, codec on, STATUS every 50,000, period 12,000, 8 ms |
| 5 `tb_rev1_core_spill` | (e) (g) | Card started, `bc_en`, `sd_mode` 2, `SPILL_TICKS` 48,000, STATUS every 100,000, period 24,000. Send TIME, then ACK and RANGE for a stretch already received (offsets from records the ESP model has got), then ready low for 3.5 ms, ready again. Then `link_src` 1 with LINK 0 for 1 ms and LINK 1 |
| 6 `tb_rev1_core_latency` | delay figures | Period 48,000 (2 kS/s), `LINK_CTRL` default speed 8 MHz, **timeout left at its default**. Four phases with a `MARK`: raw with `xfer_recs` 1, coded 1, raw 5, coded 5; 10 samples each (15 for 5) |

The trials took 90 to 180 s of real time each with several running at once, about 6 s per
simulated millisecond. Keep each manifest under five minutes and give each `timeout: 1200`.
If one is slower, shorten it, but never below the point where its named event happens: the
checker insists on the events.

**Additions after the review.** Scenarios 2 and 3 ask for STATUS records (period 50,000).
Scenario 4 goes on for 1.5 ms with the IMU alone and 1.5 ms with the magnetometer alone
(`SENSOR_EN tick mask` in `.ev`), and the bench writes `INT tick dev` at every rising
interrupt line once the set-up is done. Registers `45` and `6B` are logged in every
scenario; `51`, `62`, `63`, `64` again once scenario 4's card session has closed.

### 5.3 `tools/rev1/check_e2e.py`

```
check_e2e.py check PREFIX       reads PREFIX.ev, .xfer and, if the scenario has one, .card
check_e2e.py selftest           damages good made-up data; every damage must be caught by name
```

Imports `record`, `codec_ref` and, for reading `.xfer`, `check_link` (`read_xfers`,
`split_transfer`) from its own folder. Exit 1 on any fault. `split_transfer` already
accepts zero padding.

**Building the stream.** Take every record of every transfer; keep the first at each
offset; a second one at the same offset must be equal in every byte except `t_tx` and the
CRC. Sort by offset (no scenario wraps the 32 bits).

**Expected EMG samples are computed here, not read from the DUT:**

- Pattern: for channel `c`, state starts at `c+1` and steps
  `s = (s >> 1) ^ (0xB400 if s & 1 else 0)` after each sample. Realistic sample `k`:
  `ph = (k + 8*(c % 32)) & 255`, triangle `((255-ph) << 7) - 8192` if `ph & 128` else
  `(ph << 7) - 8192`, plus `(s >> 12) - 8`. This model matched every one of the 517 pattern
  samples received in the trials.
- Emulator: channel `c` of position `p` is word `p*32 + c%32` of file `c // 32` in the order
  chip0_A, chip0_B, chip1_A, chip1_B; position rises by one per sample, modulo 256. Cut each
  line of the memory files at `//`. The first position is taken from the first record.

With the pattern, the EMG record with `seq` `k` holds sample `k` counted from reset. That
holds because only scenario 0 clears `seq`, and it uses the emulator, where the first
position is free.

| Check | Scenarios | Pass condition |
|---|---|---|
| `whole` | all | every record parses, CRC right, legal type and length (`record.check` with `strict`, which now expects 32-byte STATUS); each transfer is whole records |
| `complete` | all but 3 | offsets run from the first to `WR_DONE_OFF` without a gap |
| `emg` | all | through `codec_ref.StreamDecoder` in offset order, every EMG record gives exactly the expected sample; the samples run from the first `seq` received to `EMG_SEQ` - 1, less the lost ones in 3 |
| `seq` | all | `seq` of each class rises by one from its first value, except across a gap in 3; the EMG class starts at 0 |
| `start` | all | the first offset is not behind the `WR_DONE_OFF` of the `STREAM 1` line: nothing from before streaming was enabled |
| `codec` | 1 | both record types appear; RAW16 only before the first switch; COMPRESSED after it; a KEYFRAME, which is RAW16, at each switch on and every 8 samples; the count agrees with `44` |
| `outage` | 2 | `LIVE_DROPS` at least 20, `RECS_BACKFILL` at least that, `BACKFILL_LOST` 0, `HOLD` lasted at least 4 ms, and no transfer began while ready was held low, apart from one already deciding |
| `loss` | 3 | the bytes missing are more than 0 and **equal** `BACKFILL_LOST`; `RING_DROPS` 0; one gap; everything after the gap complete |
| `counters` | all | `RECS_LIVE + RECS_BACKFILL` = records received, duplicates included; `BYTES_SENT` = their bytes; `XFERS_SENT` = transfers |
| `resend` | 5 | the records of the RANGE arrive a second time, exactly those with offsets in `[from, to)`; `RECS_BACKFILL` includes them; `N_IGNORED` 0 |
| `card` | 4, 5 | header sector: `HDEMGSD1`, version 1, session 1, `s0_off`, `unix_s`, sector 2,048, CRC. Then whole records with rising offsets, zeros to the end of the sector, nothing written elsewhere. Every card record also received over the link is equal except `t_tx` and CRC |
| `card_all` | 4 | the first record is at `s0_off`, no gap, the end is `CARDSTOP` |
| `card_spill` | 5 | the image starts at the ACK offset, has no gap, and holds every record made between the ACK and the end of the outage |
| `sensors` | 4 | IMU sample `n` byte `k` = `(13n + 19k + 0x40) & 255`, magnetometer `(11n + 37k + 0xC1) & 255` with byte 6 masked by `FC`; `n` rises by one; counts match `SENS` and `IMU_COUNT`, `MAG_COUNT`; at least 10 of each |
| `time` | 5 | one TIME record with the values sent, `t_cap` within 200 us before the `TIME` event's end, `emg_seq` equal to the EMG records with an earlier `t_cap`, give or take 1; the card header has the same second, or the next |
| `status` | 4, 5 | `t_cap` steps by the period, within one record time; `live_drops`, `ring_drops`, `backfill_lost`, `oldest_off` never fall and never exceed the final registers; `ack_off` is 0 before the ACK and its offset after |
| `latency` | 6 | reported, see below |

Added after the review:

| Check | Scenarios | Pass condition |
|---|---|---|
| `counters`, `state` | all | FRAMES = `EMG_SEQ`; DGRAMS = `XFERS_SENT`; `SC_STATE` says streaming, ring ready, tested, two chips |
| `outage` | 2 | STALLS between 0.9 and 1.25 times the ticks ready was held low |
| `status` | 2 to 5 | every field: the counters never fall or pass their registers; `emg_overruns` = `43`; `sd_sector` passes 2,048 with a card and stays there without; `state` shows streaming, the ring, the card mode and, with a card, an open session; in 2 and 3 it follows the ready line, and the last record equals `59`, `4E`, `7B` and is within 8 kB of `4D` |
| `sensors` | 4 | every `t_cap` is within 8 ticks after an interrupt edge of its own device, one edge per record; each device alone gives records and the disabled one none; `6B` holds both identities and "set-up done" |
| `card_all` | 4 | `RDB_CUR` = `CARDSTOP`, `RDB_LOST` 0, `SD_WRITTEN` and the next sector agree with the image, the card is block addressed, `SD_MAX_BUSY` not 0 |

**The latency report.** For each phase, over records that arrived live (offset higher than
any before): minimum, median and maximum of `t_tx - t_cap` and of *end of transfer* `-
t_cap` in microseconds. `t_tx` is stamped when byte 12 leaves, so the second figure is the
one that counts for the 5 ms budget. Print it, and fail only on nonsense: any value
negative, or a maximum above `(xfer_recs - 1) * period + 1 ms`. Trial values at 2 kS/s,
8 MHz:

| | `t_tx - t_cap` min / median / max | end of transfer - `t_cap` |
|---|---|---|
| raw, 1 record | 11.9 / 11.9 / 11.9 us | 83.4 / 83.4 / 83.4 us |
| coded, 1 record | 16.8 / 16.9 / 20.0 us | 50.3 / 51.4 / 91.4 us |
| raw, 5 records | 296 / 1,154 / 2,012 us | 367 / 1,367 / 2,367 us |

(8, 8 and 15 records. Coded with 5 was not measured under default settings.) A transfer of
five costs up to four sample periods; with one record the FPGA uses under 0.1 ms.

**Bench-side `regs` check (scenario 0).** Over the UART through the core:

- reset values: `40` 0, `41` 01000000, `48` 3030, `54` 0605, `55` 00075300, `5F` 0, `60`
  800, `66` 0, `69` 00493E00, `70` 0, `71` 05B8D800, `72` 0;
- identities: `4A` = `00805D9D` (byte 0 lowest), `4B` the same but for its own `ID2`, `1E` = `004E0006`, and after
  `W 54 0000xx05` the low byte of `1E` follows;
- write and read back one register in each group: `41`, `55`, `60`, `67`, `73`, `74`, then
  restore;
- `R 47` answers an error; `W 46 0` answers an error;
- pass-through reads: `W 6A 01027500` gives `47` in `6B` bits 23:16;
- `42` shows `active_port` as the bench drives it (all four values) and bit 4 follows
  `sdio_d[2]`;
- override: `W 40 00000011`, `31`, `51`, `71` give `port_ovr_en` 1 and `port_ovr` 0 to 3.

**Self-test damages**, at least: a flipped payload bit; the same with the CRC made right (only
`emg` can see it); a record removed; two records swapped in `seq`; a duplicate with changed
contents; a COMPRESSED record in the wrong place; `BACKFILL_LOST` off by 4; a card record
removed; a card byte flipped; a card tail cut; a sensor sample repeated; a TIME value off
by one; a STATUS counter that falls; wrong `emg_overruns` or `sd_sector` in STATUS; a
sensor `t_cap` that is late; a record from a disabled sensor; DGRAMS off by one; STALLS
too small; no `END`; an empty `.xfer`.

### 5.4 Manifests for the core

`fpga/sim/rev1/tb_rev1_core_raw.f`, and the same with `SCEN` 1 to 6 for `codec`, `outage`,
`loss`, `card`, `spill`, `latency`:

```
# rev1_core end to end: raw streaming, registers, port override
tb_rev1_core
fpga/sim/tb_rev1_core.sv
fpga/sim/models/esp_hd_model.sv
fpga/sim/models/psram_model.sv
fpga/sim/models/sd_card_model.sv
fpga/sim/models/icm42688_model.sv
fpga/sim/models/mmc5983_model.sv
fpga/rtl/rev1/rev1_core.sv
fpga/rtl/rev1/rev1_regs.sv
fpga/rtl/rev1/emg_stage.sv
fpga/rtl/rev1/fast_codec.sv
fpga/rtl/rev1/rec_mux.sv
fpga/rtl/rev1/crc32_byte.sv
fpga/rtl/rev1/ring_top.sv
fpga/rtl/rev1/ring_wr.sv
fpga/rtl/rev1/ring_rd.sv
fpga/rtl/rev1/ring_arb.sv
fpga/rtl/rev1/psram_qpi.sv
fpga/rtl/rev1/link_tx.sv
fpga/rtl/rev1/link_fifo.sv
fpga/rtl/rev1/link_asm.sv
fpga/rtl/rev1/link_shift.sv
fpga/rtl/rev1/stream_ctrl.sv
fpga/rtl/rev1/backchan_rx.sv
fpga/rtl/rev1/sd_spi_writer.sv
fpga/rtl/rev1/sens_reader.sv
fpga/rtl/rev1/sens_spi.sv
fpga/rtl/rx/ctrl_regs.sv
fpga/rtl/rx/uart_rx.sv
fpga/rtl/rx/uart_tx.sv
fpga/rtl/rx/spi_master.sv
fpga/rtl/rx/miso_phase_select.sv
fpga/rtl/rx/diag_mem.sv
fpga/rtl/gen/pattern_gen.sv
fpga/upstream/rhd2164-emulator-rtl/rhd2164_emulator.sv
fpga/upstream/rhd2164-emulator-rtl/spi_frontend.sv
fpga/upstream/rhd2164-emulator-rtl/command_decoder.sv
fpga/upstream/rhd2164-emulator-rtl/register_file.sv
fpga/upstream/rhd2164-emulator-rtl/ddr_miso.sv
arg: -Ptb_rev1_core.SCEN=0
timeout: 1200
post: python3 tools/rev1/check_e2e.py selftest
post: python3 tools/rev1/check_e2e.py check fpga/sim/rev1/build/tb_rev1_core_0
```

The self-test line is in the `raw` manifest only. The runner writes
`build/<manifest>.log`, so the bench must not use the ending `.log`.

### 5.5 `tb_rev1_top.sv` on the new top

Every one of the 72 checks stays, one of them narrowed. Changes:

| What | Why |
|---|---|
| `HDR_BYTES` 24, `FRAME_BYTES` = 24 + 256 + 4 = 284, `DATA_BYTES` 1,420 | record v3. Magic is still at byte 0 and `n_ch` at byte 16 |
| `W 55 00000000`, then `W 40 00000001`, before the port loop in (c), and in (i) on the second board | streaming is off after reset. With timeout 0 every transfer holds exactly 5 records, which `EXP_BYTES`, the "drop the first transfer" rule and the lamp check all rely on |
| "data lines driven in the gap": count `gap_bad` only after the FIRST of the two chip-select pulses (a toggle, cleared with `mon_en`) | it now looks 40 ns after both. The interim core held the lines for 16 clocks after a transfer; `link_tx` releases them as soon as the second pulse has ended if ready is low, which `DESIGN.md` 5.4 allows. In the trial it failed twice, both times after WR_DONE with ready low, and never in the real gap. This is the one check whose condition changes |
| (g) after the button | nothing to add: it only reads registers |
| header text and the comment "Every input pad the interim core ignores" | out of date |

`check_idle` in (a) must stay within 200 us of reset, before the PSRAM start-up touches
its pins; it does now (about 10 us). `walk_inputs` keeps reading the `core_*` nets.

New checks, added to `EXPECTED_CHECKS`:

| Name | Pass condition |
|---|---|
| "nothing sent before streaming is enabled" | `run` on for 1 ms after reset with ready high: no edge on `qspi_cs_n`, data lines low |
| "both PSRAM chips answer" | two `psram_model #(.ADDR_ALIAS(1'b1))` with default waits on `buf_io`, `buf_cs_n`, `buf_clk`: `4A` reads `00805D9D`, `4B` the value of the second model's own `ID2` |
| "sensor pins" | both sensor models on the pins, pass-through read of `75h` gives `47` |
| "back-channel pins" | `W 40 00000003`, a LINK message at 115,200 baud on `sdio_d[1]`: `5B` reads 1; `42` bit 4 follows `sdio_d[2]` |
| "card pins released until enabled, then driven" | after `W 5F 00000001`: `sd_cmd` and `sd_dat[3]` ignore the pull, `sd_dat[2:0]` follow it, `sd_dat[3]` is 1; released again after `W 5F 0`. `61` bit 0 follows `sd_cd_n` and inverts with `sd_cd_inv` (allow 1 ms for the debounce) |
| "imu_sync pad" | force `dut.core_imu_sync_oe` and `core_imu_sync_out`: the pin follows with one clock; release |
| "port override from the register" | switch on port A, `W 40 00000051`: traffic on port C only |
| "card starts through the pins" | `sd_card_model` on `sd_clk`, `sd_cmd`, `sd_dat[0]`, `sd_dat[3]` behind an enable: `W 5F 00000101`, then `61` shows `sd_init_ok`, block addressed, no error code, no model error |

Changed after the review: `walk_inputs` reads the input ports of `u_core`, not the top's
`core_*` nets, so that a swapped port connection shows; "imu_sync pad" forces the signals
in `sens_reader`, not the nets. Two things in the bench work around the clock stub, not the
board: it rounds the 96 MHz period down, which puts the card's 400 kHz a fraction too high
(`defparam ... CLKOUT0_DIVIDE_F = 10.002`), and its 96 and 192 MHz clocks restart out of
step with each other depending on when the button is let go (the second board's button is
let go at a fixed place on the stub's grid).

Attaching models changes what the undriven pins do during `check_idle` and `walk_inputs`:
connect them through a bench enable that is off in (a).

**Manifest.** Remove `rx_top.sv`, `frame_builder.sv`, `dgram_mem.sv`, `slot_fifo.sv`,
`qspi_master.sv`; add the `fpga/rtl/rev1/` files of 5.4 (keep `port_sel.sv`) and the PSRAM and
sensor models. Raise `timeout:` to 1800 (trial, without the
new checks: 6 min 18 s with other jobs running). Both `post:` lines stay.

### 5.6 What to run

```
./fpga/sim/run_rev1_sim.sh tb_rev1_core
./fpga/sim/run_rev1_sim.sh tb_rev1_top
REV1_SKIP=1 ./fpga/sim/run_sim.sh
python3 tools/rev1/check_top_ports.py
```

`run_rev1_sim.sh` matches by substring, so the first line runs all eight.

### 5.7 `tb_rev1_core_wiring.sv`

Most status values are zero, and most settings at their reset values, in the scenarios, so
a swapped, tied or forgotten connection passes there. This bench models no device. For each
connection it forces the source (a module's output, a core register, a core input) to two
values and requires the destination port to follow, between two clock edges so that no
flip-flop takes a forced value. The places where the core combines or delays something are
checked by value: the clear strobes, reader B's handshake with `sd_drain`, the gated
`live_drop`, card-detect polarity, the tied inputs, `stopped`, the two synchronisers and the
reset copies. It counts its rows, so a row cannot be lost quietly. **A new connection in the
core needs a row here.** It runs in under a second. It shows that each setting reaches its
module's port; what the module then does is that module's own bench.

## 6. Mutations the benches must catch

Make each in a scratch copy, run the scenario named, and list the check that failed.

| # | Breakage | Caught by |
|---|---|---|
| 1 | `live_drop` to `stream_ctrl` not gated with `stream_en` | `start` (0) |
| 2 | TIME and STATUS swapped in the `rec_mux` data vector only | `whole` or `time` (5) |
| 3 | `sd_drain` left out of `rdb_ready` | needs a card fault: add to scenario 5 a card pulled in mid-session after the image was judged; `drained` |
| 4 | `rda_from` and `rda_to` swapped | `complete` (2) |
| 5 | `stream_ctrl.ack_msg_off` fed from its own `ack_off` | `card_spill`, `status` (5) |
| 6 | `link_en` tied to 1 | LINK 0 in scenario 5: no transfer may begin while it holds |
| 7 | `esp_ready` tied high in `link_tx` | ESP model errors (2) |
| 8 | `drop_len` cut to 8 bits | **not** by the scenarios (see below); `tb_rev1_core_wiring` |
| 9 | `psram_id0` and `psram_id1` crossed, or `imu_id` and `mag_id` | `regs`; give the two PSRAM models different ID bytes to see the first |
| 10 | `flag_realistic` tied low | add to `emg`: flag bit 0 equals MODE bit 0 |
| 11 | sample timer without the `src_busy` test | `overdue` (0) |
| 12 | `sd_cd_inv` left out | top: card check |
| 13 | in the top, `sd_dat[3]` and `sd_dat[0]` swapped, or `sd_dat[2:0]` driven | top: card check |
| 14 | in the top, `buf_cs_n` bits crossed | not visible with equal chips: use different ID bytes, "both PSRAM chips answer" |
| 15 | `clear_stb` not joined to `emg_stage.clear` | `cleared` (0) |

Row 8 was tried and scenario 2 passes with it. The range end then falls short inside the
last dropped record, and the reader sends whole records, so that record is sent all the same:
nothing that arrives differs. Only `BF_TO` during an outage would show it. The wiring bench
catches it.

Rows 3, 9, 10 and 14 ask for a small addition to the stimulus or a check; those
additions are part of the plan. For 9 and 14 set `ID2` of the second PSRAM model to another
value and expect `4B` accordingly (`psram_qpi` accepts a chip by `ID0` and `ID1` only).

## 7. Calls made

1. **`link_tx` is the real one.** The status file's port list matches it.
2. **`live_drop` is gated with `stream_en`** (3.4). `DESIGN.md` does not say what a refusal while
   streaming is off means.
3. **`stopped`** = not running, not streaming, both sensors off.
4. **Version-2 counters** `10` to `14` and CAPS get the meanings in 3.2. `REGISTERS.md` covers only
   `40` to `7F`, so this needs a place in `DESIGN.md` 7 or `CONTRACTS.md`.
5. **`esp_ready` has two synchronisers**, in `link_shift` and in the core (3.5). The task asks for
   exactly one; that would need a new output on `link_tx`, which belongs to the other session.
6. **Card pins are released while `sd_enable` is 0** (new port `sd_oe`). `DESIGN.md` 5.5 and 6 do
   not say; this keeps the top's idle check true and leaves an unused slot undriven.
7. **`xfer_pulse` is not used by the top's lamp**, because the lamps stay as they are.
8. **The top's `QSPI_DIV` parameter goes**, `LINK_CTRL` replaces it.
9. **CTRL bit 1 clears everything** the two Rev1 clear strobes clear, plus the core's own counters.
   The `link_tx`, card and sensor counters have no clear; only reset zeroes them.
10. **Timing parameters are split** (`SC_CLK_HZ`, `SD_MS_HZ` beside `CLK_HZ`) so that a bench can
    shorten the milliseconds without touching the bus dividers.
11. **Seven manifests, not one.** Each stays within five minutes, but together they add about 15
    minutes to a full run on this machine. The coordinator should know before CI runs them all.
12. **Loss is judged against `BACKFILL_LOST` alone**, with `RING_DROPS` required to be 0.
    `RDA_LOST` counts the same bytes again as seen by the reader; do not add the two.
13. **The spill card image starts at the last ACK**, so it includes records the ESP had already.
14. **No register is added.**
15. **One check of `tb_rev1_top` is narrowed** (5.5), because the drive rule changed with `link_tx`.

### Believed wrong or missing in `DESIGN.md`

1. Section 7: what registers `10` to `14` and CAPS mean on Rev1; that MODE bit 1 does nothing.
2. Section 5.4: with `enable` low `link_tx` reports every record as a drop, and `LIVE_DROPS`
   counts them. Say so, and that the core gates the report.
3. Section 5.3: who drives `stopped`, and that running sensors count.
4. Section 5.5 or 6: the state of the card pins while the card is off.
5. Section 2: `esp_ready` is needed by two modules; "synchronised once" does not hold as built.
6. Sections 5.4 to 5.6: no way to zero the link, card and sensor counters short of a reset.
7. Section 5.2: PSRAM start-up runs once after reset; a chip that failed cannot be tried again
   without the button.
8. Section 5.5: the card at 12 MHz does not keep up with raw data at the fastest sample rate. The
   design rate (2 kS/s, 568 kB/s) is fine. A table of which rates fit which path would help.
9. Section 8: the spill session starts at the last ACK, so an ACK that is not a record boundary
   costs the card up to one index step (64 kB). The rule is stated for the reader, not for the card.
