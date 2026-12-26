# Brief M1B: board top for the Rev1 pins, and headstage port select

> Corrected after this brief was written (the code follows the corrections):
> `imu_sync` is **released** from power-up, not driven low (`DESIGN.md` 5.6 and
> 6), and the pad registers carry `DONT_TOUCH` instead of `KEEP`. Where this
> brief says otherwise, `DESIGN.md` wins.

## 1. Purpose

`port_sel` connects one of four headstage ports to the receiver and keeps the
other three idle. `hdemg_rev1_top` is the real board top: pins, clock, reset,
pad flip-flops, port select and lamps, with today's `rx_top` inside as an
interim core. Work package M7 will replace that core with `rev1_core`; nothing
else in the file should have to change.

Sources: `DESIGN.md` 1, 2, 5.4, 6, 9, 10; `BOARD.md`;
`datasheets/esp32c5.md` ("Rules for the FPGA"); `briefs/M1A.md` 3.3.

Numbers marked **(measured)** came from a throwaway prototype of this design,
with scratch copies of `rx_top`, `ctrl_regs` and `spi_master` patched for the
M1A parameters, run in Icarus 13. If yours differ, find out why; do not edit
the expected value to match.

**Depends on M1A.** `rx_top` must have the parameters `CS_HOLD`, `ID_VALUE`,
`SPI_DIV_RESET` and `SPI_DIV_MIN`. If they are not in the working copy yet, build
and test `port_sel` and the Python script first. Do not edit anything under
`fpga/rtl/rx/`.

## 2. Files

| File | Change |
|---|---|
| `fpga/rtl/rev1/port_sel.sv` | new |
| `fpga/boards/hdemg_rev1_top.sv` | new |
| `fpga/sim/tb_rev1_port_sel.sv`, `fpga/sim/tb_rev1_top.sv` | new |
| `fpga/sim/rev1/tb_rev1_port_sel.f`, `fpga/sim/rev1/tb_rev1_top.f` | new |
| `tools/rev1/check_top_ports.py` | new |
| `fpga/sim/unisim_stubs.sv` | no change expected: `IBUF`, `BUFG`, `MMCME2_BASE`, `IBUFDS`, `OBUFDS`, `IOBUF` are all there |

## 3. Modules

### 3.1 `port_sel.sv`

```systemverilog
module port_sel (
    input  wire        clk,           // 96 MHz
    input  wire        rst_n,         // synchronous, active low

    input  wire [3:0]  conn_sel,      // DIP switch, asynchronous, high = on; bit 0 = port A
    input  wire        ovr_en,        // 1: ovr_port selects, the switch is ignored
    input  wire [1:0]  ovr_port,      // 0..3 = A..D; synchronous to clk

    // core side
    input  wire        cs_n,
    input  wire        sclk,
    input  wire        mosi,
    output wire        miso0,         // the selected port's MISO1
    output wire        miso1,         // the selected port's MISO2

    // port side, bit k = port k. Register these in the pads (see below)
    output wire [3:0]  p_cs_n,
    output wire [3:0]  p_sclk,
    output wire [3:0]  p_mosi,
    input  wire [3:0]  p_miso1,
    input  wire [3:0]  p_miso2,

    output reg  [1:0]  active_port    // the port in use now
);
```

No parameters. Registers: `sel_s1[3:0]` and `sel_s2[3:0]`, both
`(* ASYNC_REG = "TRUE" *)`, reset 0; `active_port`, reset 0.

Combinational:

- `sw_port` = lowest k with `sel_s2[k]` = 1, else 0.
- `want` = `ovr_en ? ovr_port : sw_port`.
- For each k: when `rst_n` is high and `active_port == k`, `p_cs_n[k] = cs_n`,
  `p_sclk[k] = sclk`, `p_mosi[k] = mosi`. Otherwise 1, 0, 0.
- `miso0 = p_miso1[active_port]`, `miso1 = p_miso2[active_port]`.

**The one rule:** at a clock edge where `cs_n` is high, `active_port <= want`.
Where it is low, `active_port` keeps its value.

Switch change, chip select high (E0 is the first edge that sees the new level):

| Edge | `sel_s1` | `sel_s2` | `active_port` |
|---|---|---|---|
| E0 | new | old | old |
| E1 | new | new | old |
| E2 | new | new | **new** |

An override change is visible in `active_port` after the first edge that sees it.

Change on the same edge as chip select falls (the core's `cs_n` is a register):

| | before the edge | after the edge |
|---|---|---|
| core `cs_n` | 1 (so the change is allowed) | 0 |
| `active_port` | old | new |
| `p_cs_n[old]` | 1 | 1 |
| `p_cs_n[new]` | 1 | 0: gets the whole command |

There is no added clock in either direction. The port outputs come from gates
and may glitch when `active_port` and `cs_n` move together, so they must go
through the pad flip-flops before they leave the chip. Say so in the header.

Header must also explain: why the change waits for chip select (a change inside
a command gives one chip half a command and another chip the other half); and
what is *not* promised (section 4, item 3).

### 3.2 `hdemg_rev1_top.sv`

#### Parameters

```systemverilog
module hdemg_rev1_top #(
    parameter int BAUD     = 115_200,      // debug UART; the testbench speeds it up
    parameter int QSPI_DIV = 6,            // ESP link clock = 96 / (2 * QSPI_DIV) MHz: 8 MHz
    parameter int LED_SEC  = 96_000_000,   // clocks in one second, for the lamps only
    parameter bit WITH_EMU = 1'b0,         // 1: on-chip emulated headstages (MODE bit 3)
    // Emulator playback memories; used only when WITH_EMU = 1
    parameter MEM_C0A = "chip0_A.mem",
    parameter MEM_C0B = "chip0_B.mem",
    parameter MEM_C1A = "chip1_A.mem",
    parameter MEM_C1B = "chip1_B.mem"
) (
```

#### Ports

Names and widths are those of `hdemg_rev1_pincheck_top.sv`, 38 ports, 110 pins.
Three directions are narrower, so nobody can drive those pins by mistake.

```systemverilog
    input  wire        clk_100m,
    input  wire        rst_btn,                    // active high
    output wire [3:0]  afe_csn_p,   afe_csn_n,     // [0]=A .. [3]=D
    output wire [3:0]  afe_sclk_p,  afe_sclk_n,
    output wire [3:0]  afe_mosi_p,  afe_mosi_n,
    input  wire [3:0]  afe_miso1_p, afe_miso1_n,
    input  wire [3:0]  afe_miso2_p, afe_miso2_n,
    input  wire [3:0]  conn_sel,                   // high = on
    output wire        qspi_sclk,
    output wire        qspi_cs_n,                  // pin check: inout
    inout  wire [3:0]  qspi_dq,
    input  wire        esp_ready,                  // pin check: inout
    input  wire [3:1]  sdio_d,                     // pin check: inout
    output wire        buf_clk,
    output wire [1:0]  buf_cs_n,                   // one per PSRAM chip
    inout  wire [3:0]  buf_io,
    output wire        sd_clk,
    inout  wire        sd_cmd,
    inout  wire [3:0]  sd_dat,
    input  wire        sd_cd_n,
    output wire        sens_sclk,
    output wire        sens_mosi,
    output wire        imu_cs_n,
    output wire        mag_cs_n,
    input  wire        imu_miso,
    input  wire        mag_miso,
    input  wire        imu_int1,
    input  wire        mag_int,
    inout  wire        imu_sync,
    input  wire        uart_rx,
    output wire        uart_tx,
    output wire [2:0]  led,                        // high = lit
    inout  wire [25:0] gpio
);
```

#### Layout of the file

Four blocks, in this order, each with a banner comment:

1. **Clock and reset** (permanent)
2. **Core** (interim; M7 replaces this block and only this block)
3. **Port select and pads** (permanent)
4. **Lamps** (permanent)

Blocks 2 and 3 meet only at the `core_*` nets below. The interim block ties the
ones it does not use to constants.

| Net | Dir (from the core) | Interim value |
|---|---|---|
| `core_spi_cs_n`, `core_spi_sclk`, `core_spi_mosi` | out | `rx_top` |
| `core_miso0`, `core_miso1` | in | `rx_top` |
| `core_ovr_en`, `core_ovr_port[1:0]` | out | 0, 0 |
| `core_active_port[1:0]` | in | unused |
| `core_qspi_cs_n`, `core_qspi_sclk`, `core_qspi_dq[3:0]` | out | `rx_top` |
| `core_qspi_dq_oe` | out | the drive rule below (`rx_top`'s own `qspi_dq_oe` is a constant 1: leave it open) |
| `core_esp_ready` | in | to `rx_top` |
| `core_sdio_d[3:1]` | in | unused |
| `core_buf_clk`, `core_buf_cs_n[1:0]`, `core_buf_dq_out[3:0]`, `core_buf_dq_oe` | out | 0, `2'b11`, 0, 0 |
| `core_buf_dq_in[3:0]` | in | unused |
| `core_sd_clk`, `core_sd_cmd_out`, `core_sd_cmd_oe`, `core_sd_dat_out[3:0]`, `core_sd_dat_oe[3:0]` | out | all 0 |
| `core_sd_cmd_in`, `core_sd_dat_in[3:0]`, `core_sd_cd_n` | in | unused |
| `core_sens_sclk`, `core_sens_mosi`, `core_imu_cs_n`, `core_mag_cs_n` | out | 1, 0, 1, 1 |
| `core_imu_sync_out`, `core_imu_sync_oe` | out | 0, **1** (driven low) |
| `core_imu_miso`, `core_mag_miso`, `core_imu_int1`, `core_mag_int` | in | unused |
| `core_uart_rx`, `core_uart_tx` | in, out | `rx_top` |
| `core_run`, `core_link_fail` | out | `rx_led[0]`, `!core_mode[2] && !link_good` |

`oe` high means drive. `sd_dat` has one enable per line because M7 drives
`sd_dat[3]` (chip select) and listens on `sd_dat[0]`.

#### Block 1: clock and reset

- `IBUF`, `MMCME2_BASE`, `BUFG` exactly as in the pin-check top (`CLKIN1_PERIOD`
  10, `DIVCLK_DIVIDE` 5, `CLKFBOUT_MULT_F` 48, `CLKOUT0_DIVIDE_F` 10,
  `RST(rst_btn)`). Add `CLKOUT1_DIVIDE(5)`, 192 MHz; its `BUFG` goes inside the
  `WITH_EMU` generate block.
- `arst_n = mmcm_locked & ~rst_btn`.
- `rst_sync[3:0]`, initial value 0: cleared asynchronously by `arst_n` low,
  otherwise shifts in a 1. `rst_n = rst_sync[3]`.

**The clock stops while the button is held**, because the button resets the
MMCM. A register with a synchronous reset would keep its last value: a chip
select low, or the ESP data lines driven into a module that is rebooting. So
**every output pad flip-flop is cleared asynchronously by `rst_n`** and released
in step with the clock. This is the only place in Rev1 with an asynchronous
reset; put the reason in the header.

#### Block 2: interim core

```systemverilog
rx_top #(
    .BAUD(BAUD), .QSPI_DIV(QSPI_DIV), .HAS_EMU(WITH_EMU),
    .CS_HOLD(2), .ID_VALUE(32'h1C10_0003), .SPI_DIV_RESET(3), .SPI_DIV_MIN(1)
) u_core ( ... );
```

Its ports are in `fpga/rtl/rx/rx_top.sv`; M1A adds none. Banner:
`INTERIM CORE: work package M7 replaces everything between these two lines with
rev1_core.`

**Drive rule for the ESP data lines** (`DESIGN.md` 5.4), part of this block,
because `link_tx` will supply `dq_oe` itself later:

- `rdy_s` = one more flip-flop after the pad flip-flop `core_esp_ready`
  (together a two-flop synchroniser), reset 0.
- `need = rdy_s || !core_qspi_cs_n`.
- `hold[4:0]`, reset 0: loads 16 while `need`, else counts down to 0.
- `core_qspi_dq_oe = need || (hold != 0)`.

The 16 clocks do two jobs. One transfer is two chip-select pulses, `WRDMA` and
`WR_DONE`, 8 clocks apart (`CS_GAP` in `qspi_master.sv`); without the hold the
lines would float between them when the ESP is not ready. And if ready is high
for one clock only, the hold bridges the time until chip select falls.

When ready rises with a transfer waiting (E0 = the pad flip-flop captures it):

| Edge | |
|---|---|
| E0 | `core_esp_ready` = 1 |
| E1 | `rdy_s` = 1, so `core_qspi_dq_oe` = 1 |
| E2 | pad enable on: **lines driven low** |
| E3 | `core_qspi_cs_n` falls |
| E4 | `qspi_cs_n` pin falls, two clocks after the lines were driven |

After the last need the lines are released about 18 clocks (190 ns) later.

#### Block 3: port select and pads

Instance `u_port_sel`, wired to the `core_*` nets, `conn_sel` straight from the
pins, and the pad registers.

**Output pad registers**, all in one style:

```systemverilog
(* IOB = "TRUE", KEEP = "TRUE" *) reg [3:0] pad_afe_cs_n = 4'hF;
always @(posedge clk96 or negedge rst_n)
    if (!rst_n) ... <= idle value;
    else        ... <= core or port_sel net;
```

The initial value always equals the reset value:

| Pad register | Idle | Pad register | Idle |
|---|---|---|---|
| `pad_afe_cs_n[3:0]` | F | `pad_sd_clk` | 0 |
| `pad_afe_sclk[3:0]`, `pad_afe_mosi[3:0]` | 0 | `pad_sd_cmd`, `pad_sd_cmd_t` | 0, 1 |
| `pad_qspi_cs_n`, `pad_qspi_sclk` | 1, 0 | `pad_sd_dat[3:0]`, `pad_sd_dat_t[3:0]` | 0, F |
| `pad_qspi_dq[3:0]`, `pad_qspi_dq_t[3:0]` | 0, F | `pad_sens_sclk`, `pad_sens_mosi` | 1, 0 |
| `pad_buf_clk`, `pad_buf_cs_n[1:0]` | 0, 3 | `pad_imu_cs_n`, `pad_mag_cs_n` | 1, 1 |
| `pad_buf_dq[3:0]`, `pad_buf_dq_t[3:0]` | 0, F | `pad_imu_sync`, `pad_imu_sync_t` | 0, **0** |
| `pad_uart_tx` | 1 | | |

- `_t` high releases the pin (`T` of `IOBUF`), so each `_t <= ~oe`. One `_t` bit
  per pin, even where all four are equal: a pad flip-flop serves one pad only.
  `KEEP` stops Vivado from merging them.
- Never read a pad register back into logic, for the same reason.
- `OBUFDS` for each AFE output pair, `IOBUF` for `qspi_dq`, `buf_io`, `sd_cmd`,
  `sd_dat`, `imu_sync`; plain `assign` for the other single-ended outputs.
- `gpio`: 26 `IOBUF`s with `T` = 1, as in the pin-check top. No flip-flops.

**Input pad registers**, `(* IOB = "TRUE" *)`, no reset, initial 0: the eight
`IBUFDS` outputs, `esp_ready`, `sdio_d`, the `O` side of `buf_io`, `sd_cmd` and
`sd_dat`, and `imu_miso`, `mag_miso`, `imu_int1`, `mag_int`, `sd_cd_n`. The link
to the ESP is one-way, so the `O` side of `qspi_dq` stays open. `conn_sel` and
`uart_rx` get no pad register: the modules they feed synchronise them.

A headstage signal therefore takes one clock out and one clock back, as in
`headstage_arty_s7_25_top`. `PHASE_SELECT` absorbs it.

#### Block 4: lamps

Every lamp is a register with the same asynchronous clear (reset 0), so all are
dark in reset. No `IOB` attribute needed.

- `led[1]`: toggles every `LED_SEC/2` clocks.
- `blink`: toggles every `LED_SEC/8` clocks (4 Hz), free running.
- `led[0]` = `core_run && (!core_link_fail || blink)`.
- `led[2]`: a counter loaded with `LED_SEC/20` (50 ms) on every clock
  `core_qspi_cs_n` is low, else counting down to 0; lit while not 0. One pulse
  per transfer, since the 8-clock gap is far shorter; solid under normal streaming.

Counter widths: 27 bits. `core_link_fail` is 0 in pattern mode (`MODE` bit 2),
where no sweeps run and `link_good` never rises.

#### `WITH_EMU` (second priority: only after everything else passes)

Copy the scheme of `headstage_arty_s7_25_top.sv`:

- `loop = WITH_EMU && core_mode[3]`. `port_sel` gets `cs_n = loop ? 1 :
  core_spi_cs_n`, `sclk` and `mosi` 0 while looped, so all four ports idle.
- In a generate block: `BUFG` for 192 MHz, its own 4-flop reset, one fabric
  register each on `cs_n`, `sclk`, `mosi` at 96 MHz, two `rhd2164_emulator`s,
  their MISO registered at 192 MHz.
- `core_miso0/1 = loop ? emulator : port_sel`.

If it cannot be finished cleanly, keep the parameter, leave the block out, and
add inside `synthesis translate_off` an `initial if (WITH_EMU) $fatal(...)`.
Say so in the report.

### 3.3 `check_top_ports.py`

```
python3 tools/rev1/check_top_ports.py [--top FILE] [--module NAME] [--pinmap FILE] [--names-only]
```

Defaults: `fpga/boards/hdemg_rev1_top.sv`, the file's stem as the module name,
`fpga/boards/hdemg_rev1_pinmap.csv`; paths relative to the repository root,
found from the script's own location. Standard library only.

1. Strip `//` and `/* */` comments. Find `module NAME`, skip `#( ... )` by
   counting brackets, take the port list the same way.
2. Split at top-level commas. Each item: optional direction, optional
   `wire`/`logic`/`reg`, optional `[a:b]` with plain integers, a name. An item
   with neither direction nor range takes both from the item before
   (`afe_csn_n` after `afe_csn_p`). Anything it cannot parse is an error,
   never skipped.
3. Expand to one entry per bit: `buf_cs_n[1]`, or the bare name when there is no
   range. Compare as sets with the non-empty `port` column of the pin map.
   Print each missing, extra or repeated name.
4. Unless `--names-only`: `esp_ready`, `sdio_d`, `conn_sel` and `rst_btn` must be
   `input`; `qspi_cs_n` and `qspi_sclk` must be `output`.
5. Success prints `check_top_ports: 110 pins, 38 ports, match`. The counts are
   computed; fewer than 100 rows in the pin map is an error. Exit 0 on a match,
   1 on any difference, 2 when a file cannot be read or parsed.

It must also pass on the pin-check top with `--names-only`.

## 4. Corner cases

1. Two or more switches on: the lowest wins. None on: port A.
2. Switch bits arrive a clock apart or bounce: another port may be selected for
   a moment, only ever between commands. No debounce.
3. Switch moved while sampling: each command goes whole to one port, but one
   sample can mix two ports, and up to 14 ticks of MISO after chip select rises
   are still being captured, so the last command's bits may come from the new
   port. Accepted: it is a person moving a switch.
4. Override switched on or off while chip select is low: waits like the switch.
5. Ready falls during `WRDMA`: the lines stay driven through the gap and
   `WR_DONE`, then are released.
6. Ready high for a single clock with a transfer waiting: exactly one transfer,
   lines driven before chip select falls.
7. Ready low for a long time: no transfer, lines released, clock low, chip
   select high.
8. Button pressed during a transfer and a sweep: every pad idle at once, though
   the clock has stopped; normal start afterwards with registers at reset values.
9. Before the first clock edge every pad is at its idle level (initial values).
10. Sampling with no headstage on the selected port: `led[0]` blinks.
11. The stub's `LOCKED` rises 1,000 ns after the button is released and a new
    press inside that time is missed. Hold the button at least 1.5 us and wait
    3 us after release.

## 5. Testbench plan

Both benches: `` `timescale 1ns/1ps ``, `default_nettype none`, a `chk` task that
counts checks and errors, and an `EXPECTED_CHECKS` literal. Print
`ALL CHECKS PASSED` and `$finish` only if `errors == 0` and
`checks == EXPECTED_CHECKS`; otherwise print both and `$fatal(1)`. A watchdog
calls `$fatal(1)`. Compare with `===`. Always-on monitors count breaches and
are checked once, at the end.

### 5.1 `tb_rev1_port_sel`

100 MHz clock is fine. Change inputs shortly after the rising edge, sample
before the next one, not on edges of the combinational outputs. Watchdog 5 ms.

"Routed to k" means: for all 8 values of (`cs_n`, `sclk`, `mosi`), port k follows
and the other three read 1, 0, 0. Set the selection with `cs_n` high first.

| Check | Pass condition |
|---|---|
| `reset idles every port` | `rst_n` low, core lines at 0, 1, 1: all ports 1, 0, 0; `active_port` 0 after a clock |
| `switch value n` (16) | routed to, for n = 0..15: `0 0 1 0 2 0 1 0 3 0 1 0 2 0 1 0`. Written out as a literal, not computed |
| `miso port k` (4) | with `p_miso1`, `p_miso2` stepping through all 256 pairs: `miso0 = p_miso1[k]`, `miso1 = p_miso2[k]` |
| `override k, switch n` (64) | routed to k whatever n is |
| `override off` | returns to the switch's port |
| `switch latency` | `active_port` changes after the third edge, not the second |
| `override latency` | after the first edge |
| `held while selected, switch` | `cs_n` low 50 clocks, switch moved: no change; changes on the first edge that sees `cs_n` high |
| `held while selected, override` | same for the override |
| `change as chip select falls` | second table in 3.1: old port never low, new port low from the start |
| `random run` | 20,000 clocks of random inputs against a small reference model: no mismatch |
| `never moved while selected` | monitor: `active_port` never changed at an edge where `cs_n` was low |
| `at most one port active` | monitor: never two bits of `p_cs_n` low |

`EXPECTED_CHECKS` = 1 + 16 + 4 + 64 + 1 + 2 + 2 + 1 + 1 + 2 = **94**.

Manifest `fpga/sim/rev1/tb_rev1_port_sel.f`:

```
# Headstage port select: switch, override, idle ports, change only between commands
tb_rev1_port_sel
fpga/sim/tb_rev1_port_sel.sv
fpga/rtl/rev1/port_sel.sv
```

### 5.2 `tb_rev1_top`

Start from `tb_chain_arty_s7_25.sv`: its UART tasks, `wait_dgram`,
`spi_frame_offset` and golden memories are the right tools.

**Set-up**

- DUT parameters: `BAUD` 6,000,000; `LED_SEC` 96,000 (one "second" is 1 ms);
  `QSPI_DIV` left at its default, so the default is what gets tested.
- One pair of `rhd2164_emulator`s on a 192 MHz clock (5.2 ns), MISO registered as
  in the chain top, 2 ns of delay each way. A variable `chip_port` says which
  port they are plugged into: they listen to that port's `_p` pins, and
  **the other three ports' MISO pairs carry the complement of the real data**.
  `_n` inputs are the complement of `_p`.
- `qspi_hd_monitor` on the ESP pins, `EXP_BYTES` 1380.
- A pull on every shared pin: `assign (weak1, weak0) pin = pull`, as in
  `tb_hdemg_rev1_pincheck.sv`. A pin that follows `pull` both ways is released;
  a pin that reads 0 with `pull` = 1 is driven.
- Speed: the MMCM stub runs its unused outputs at 960 MHz. Slow them from the
  bench with `defparam dut.u_mmcm.CLKOUT2_DIVIDE = 128;` and the same for 3 to 6.
  This cut the run time by 43 % **(measured)**: about 2.9 s of wall clock per
  simulated ms. Do not edit the stub.
- Settings for data runs: `W 01 00003000` (12,288 clocks per sample; a sweep at
  `SPI_DIV` 3 takes 11,760) and `W 02 00000002`. All 128 channels are right at
  phases 2 and 3 and at no other of 0..6 **(measured)**.
- The stub's 96 MHz period is 10.416 ns, not 10.4167. Allow for it.

**Always-on monitors** (checked at the end, disabled while the button is held):

| Check | Pass condition |
|---|---|
| `only one port selected` | never two bits of `afe_csn_p` low |
| `pairs are complementary` | `_n === ~_p` on all 12 output pairs, 1 ns after any change |
| `whole commands only` | every chip-select pulse on every port has 16 clock rises |
| `chip select low for 66 ticks` | every pulse 264 clocks: 2749 to 2751 ns, 2749.8 **(measured)**. This is `CS_HOLD` 2 at `SPI_DIV` 3; run no sweep at another `SPI_DIV` |
| `data lines driven before chip select` | at each `qspi_cs_n` fall, `qspi_dq` delayed by 15 ns is `0000`, with `pull` = 1 |
| `data lines driven in the gap` | 40 ns after each `qspi_cs_n` rise, `qspi_dq` is `0000`, with `pull` = 1 |

Keep `pull` = 1 except inside the release checks.

**Sequence**

*(a) Reset and idle.* `esp_ready` 0. Task `check_idle`: AFE pairs 1, 0, 0;
`qspi_cs_n` 1, `qspi_sclk` 0; `buf_clk` 0, `buf_cs_n` 11; `sd_clk` 0;
`sens_sclk` 1, `sens_mosi` 0; `imu_cs_n`, `mag_cs_n` 1; `imu_sync` 0 under both
pulls; `uart_tx` 1; `qspi_dq`, `buf_io`, `sd_cmd`, `sd_dat`, `gpio` follow both
pulls. One check per call:
`idle at time 0` (1 ns), `idle in reset`, `lamps dark in reset`,
`idle after reset`, `idle whatever the inputs do` (32 random values on
`sdio_d`, `imu_miso`, `mag_miso`, `imu_int1`, `mag_int`, `sd_cd_n`).

*(b) Registers.* `ID reads 1C100003`; `SPI_DIV reads 3 after reset`;
`SPI_DIV 0 reads back 1`. Then write 3 again.

*(c) Four ports.* `esp_ready` 1. For p = 0..3: set `conn_sel = 1 << p` and
`chip_port = p`, wait 1 us, note all edge counters, clear counters
(`W 00 00000002`), run, throw away the first datagram (it may hold frames from
the last port), check two, stop, wait 1 ms. Per port:

| Check | Pass condition |
|---|---|
| `port p: frames whole` | magic `A55A` and `n_ch` 128 in 10 frames |
| `port p: all 128 channels` | every frame matches the emulator memory at one offset |
| `port p: one sample per frame` | the offset steps by 1 (mod 256) through all 10 frames |
| `port p: link errors zero` | `LINK_CHECKS` (`16`) > 0; `17` and `18` read 0 |
| `port p: no overruns` | `13` reads 0 |
| `port p: carried the traffic` | its chip-select count rose by a multiple of 35, above 0 |
| `port p: the others idle` | no edge at all on the other nine lines, levels 1, 0, 0 |

*(d) Switch.* `two switches on: the lower port` (`1100`, one short run, only
port C moves); `no switch on: port A`. Then with sampling on, move the switch 8
times at uneven times, at least four of them while chip select is low:
`switch moved while sampling`: traffic was seen on at least two ports. The
always-on monitors prove that no command was cut.

*(e) ESP lines.*

| Check | Pass condition |
|---|---|
| `held low between transfers while ready` | ready high, stopped: `0000` with `pull` 1 |
| `released when not ready` | 1 us after ready falls: follows both pulls |
| `ready drops mid-transfer: finished` | drop ready 1 us into `WRDMA`: that datagram still arrives, right length |
| `released after it` | 1 us after `WR_DONE` ends: follows both pulls |
| `no transfer while not ready` | 2 ms: no `qspi_cs_n` edge, no `qspi_sclk` edge; `STALLS` (`14`) > 0 |
| `one short ready pulse: one transfer` | 11 ns pulse: exactly one datagram in the next 1 ms |
| `runs again when ready returns` | two more datagrams arrive |
| `QSPI clock is 8 MHz` | period 124 to 126 ns inside a transaction |

*(f) Lamps.*

| Check | Pass condition |
|---|---|
| `heartbeat 1 Hz` | rise to rise of `led[1]` is 1 ms ±0.1 % |
| `run lamp solid, link good` | sampling, after two sweeps: lit for 0.6 ms without a change |
| `run lamp blinks, link bad` | switch to a port without chips: rise to rise 0.25 ms ±0.1 % |
| `run lamp solid in pattern mode` | `W 03 00000004` |
| `run lamp dark when stopped` | |
| `one lamp pulse per transfer` | `led[2]` rises once per datagram and falls between them (1 datagram per 640 us, lit about 405 us) |

*(g) Button.* Sampling with ready high, `conn_sel` = 1. Wait for
`qspi_cs_n` to fall, 5 us more, then for the next `afe_csn_p[0]` fall and 1 us
more; `mon_en` 0; press. `button: pads idle at once`: `check_idle` 20 ns after
the press, and again at 2 us, ready still high (reset wins over the drive rule).
`button: lamps dark`. Release, wait 3 us, `mon_en` 1.
`button: starts clean`: `1f` reads `1C100003`, `04` reads 3, `00` reads 0.

*(h) End.* The six monitors; `ESP protocol clean` (`proto_err`, `bad_len`,
`missing_done`, `orphan_done` all 0).

`EXPECTED_CHECKS` = 5 + 3 + 28 + 3 + 8 + 6 + 3 + 7 = **63**, plus those for
`WITH_EMU` if it is built.

*(i) `WITH_EMU`, only if built.* A second instance with `WITH_EMU` 1 and the
repository's `.mem` paths, its own button held until this step and the first
instance's button held during it. `caps bit 8 set` (`1E`), then `MODE` 8, find
the phase once by a scan and write it in as a literal:
`emulator: all 128 channels`, `emulator: four ports idle`.

Watchdog 60 ms. Expected length about 20 ms simulated, 1 to 2 minutes.

Manifest `fpga/sim/rev1/tb_rev1_top.f`:

```
# The Rev1 board top from the pins: four headstage ports, ESP link, idle pins, lamps, button
tb_rev1_top
fpga/sim/tb_rev1_top.sv
fpga/sim/qspi_hd_monitor.sv
fpga/sim/unisim_stubs.sv
fpga/boards/hdemg_rev1_top.sv
fpga/rtl/rev1/port_sel.sv
fpga/rtl/rx/rx_top.sv
fpga/rtl/gen/pattern_gen.sv
fpga/rtl/rx/spi_master.sv
fpga/rtl/rx/miso_phase_select.sv
fpga/rtl/rx/diag_mem.sv
fpga/rtl/rx/frame_builder.sv
fpga/rtl/rx/dgram_mem.sv
fpga/rtl/rx/slot_fifo.sv
fpga/rtl/rx/qspi_master.sv
fpga/rtl/rx/ctrl_regs.sv
fpga/rtl/rx/uart_rx.sv
fpga/rtl/rx/uart_tx.sv
fpga/upstream/rhd2164-emulator-rtl/rhd2164_emulator.sv
fpga/upstream/rhd2164-emulator-rtl/spi_frontend.sv
fpga/upstream/rhd2164-emulator-rtl/command_decoder.sv
fpga/upstream/rhd2164-emulator-rtl/register_file.sv
fpga/upstream/rhd2164-emulator-rtl/ddr_miso.sv
timeout: 900
post: python3 tools/rev1/check_top_ports.py
post: python3 tools/rev1/check_top_ports.py --top fpga/boards/hdemg_rev1_pincheck_top.sv --names-only
```

### 5.3 What to run

```
./fpga/sim/run_rev1_sim.sh tb_rev1_port_sel tb_rev1_top
REV1_SKIP=1 ./fpga/sim/run_sim.sh     # only if unisim_stubs.sv was appended to: 8/8
```

## 6. Mutation list

Break a scratch copy, never the repository file. Report which check failed.

| # | Break | Must fail |
|---|---|---|
| 1 | highest switch wins | port_sel: `switch value 3`; top: `two switches on` |
| 2 | `active_port <= want` without looking at `cs_n` | port_sel: `held while selected`; top: `whole commands only` |
| 3 | unselected ports get the core's clock | port_sel: routing checks; top: `the others idle` |
| 4 | swap `miso0` and `miso1` | port_sel: `miso port k`; top: `all 128 channels` |
| 5 | MISO always from port A | top: `port 1: all 128 channels` |
| 6 | one synchroniser flip-flop instead of two | port_sel: `switch latency` |
| 7 | swap two AFE port indexes in the pad block | top: `carried the traffic` |
| 8 | `CS_HOLD(1)` in the top | top: `chip select low for 66 ticks` |
| 9 | leave out `ID_VALUE`, then `SPI_DIV_MIN` | top: registers |
| 10 | `core_qspi_dq_oe = 1` | top: `idle after reset`, `released when not ready` |
| 11 | drive rule without the hold counter | top: `data lines driven in the gap` |
| 12 | release whenever ready is low, even in a transfer | top: `ESP protocol clean` or the gap monitor |
| 13 | synchronous reset on the output pad registers | top: `button: pads idle at once` |
| 14 | `sens_sclk` idles low; `imu_sync` released | top: `idle after reset` |
| 15 | `core_link_fail` without the pattern-mode term | top: `run lamp solid in pattern mode` |
| 16 | swap `OBUFDS` `O` and `OB` on one pair | top: idle checks |
| 17 | rename a port, make `buf_cs_n` one bit, or make `esp_ready` an `inout` | `check_top_ports.py` exits 1 |

## 7. Calls made

1. **Three port directions are narrower than in the pin-check top**:
   `qspi_cs_n` output, `esp_ready` and `sdio_d` input. Names and widths are
   identical. The task asked for the same list and also said "inputs only"; this
   lets the compiler enforce it.
2. **Output pads clear asynchronously.** Section 10 asks for synchronous resets,
   but the clock stops while the button is held.
3. **`port_sel` adds no register**; the pad flip-flops do that job. It also
   idles every port while `rst_n` is low.
4. **"Only while chip select is high" is judged at the clock edge**, so a change
   may land on the edge where chip select falls. It does not wait for the end of
   a sweep.
5. **No debounce** on the switch.
6. **The override is tied off** in the interim top: no register exists before M7.
7. **The data lines are released about 190 ns after the last need**, not at once.
8. **`QSPI_DIV` defaults to 6** (8 MHz), the bench-proven speed that
   `DESIGN.md` 5.4 gives for `link_tx`. `rx_top` itself defaults to 2.
9. **Lamps are made in the top** from `core_run`, `core_link_fail` and the ESP
   chip select, not taken from `rx_top`'s `led`, so they survive M7. The run
   lamp is solid in pattern mode, where no link check exists. `led[2]` is solid
   while data streams.
10. **`uart_tx` gets a pad flip-flop** so that the line goes high in reset.
11. **All pads get flip-flops now**, also those the interim core leaves idle.
    Vivado will reduce them to constants until M7.
12. **The bench moves one emulator pair between ports** instead of building four
    pairs, for run time. The other ports carry inverted data, so listening to
    the wrong one cannot pass.
13. **The bench slows the stub's unused clocks** with `defparam`.

**Points in `DESIGN.md` to correct or add** (not edited here):

- 5.4: a transfer is two chip-select pulses. Say that the data lines stay driven
  in the gap, and that they must be driven before chip select falls. `link_tx`
  (M5) needs the same two rules.
- 5.4 and 6: say that reset releases the data lines and idles every pad even
  though the clock has stopped.
- 6: does not say when a port change may take effect, nor that one sample can
  mix two ports when the switch moves during sampling. Nothing marks it.
- 6: `led[0]` in pattern mode is not defined.
- 6: "every PSRAM, ESP, card and sensor pad has one flip-flop in each
  direction" means asynchronous inputs reach a module's two-flop synchroniser
  one clock late. Harmless, but M5 and the desktop modules should know.
- 1 and `BOARD.md`: neither says whether the `conn_sel` lines have resistors on
  the board, and the pin file sets no pull. If the switch only closes to 3.3 V,
  an open line floats and the port is random. Check in Altium (package DA).
- 5.6: if reset strikes during a sensor transfer, `sens_sclk` goes high and
  `sens_mosi` low together, which can break the rule that data never changes
  while the clock is high. It matters from M7 on; decide then.
- 2: `CS_HOLD` and the rest are described as "two parameters added"; see M1A.
- The header of `hdemg_rev1_pincheck_top.sv` still says 109 nets; it is 110.
