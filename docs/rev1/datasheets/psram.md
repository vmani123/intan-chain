# PSRAM facts for the FPGA driver

Board part: ISSI IS66WVS16M8FBLL-104NLI, two chips. Possible substitute: AP
Memory APS6404L-3SQR.

"p.10" means page 10 of the ISSI datasheet. "A p.10" means page 10 of the
APS6404L datasheet. **Derived** marks a value worked out here, not printed in a
datasheet. Tables and timing figures were read from the page images, not only
from the text extract.

Short answers:

- **48 MHz is allowed** by the datasheet, and so is 24 MHz.
- **A 32-byte burst breaks the chip-select limit at 16 MHz and below.** It fits at 24 and 48 MHz.
- **Reading all 8 ID bytes in SPI mode at 24 MHz breaks the same limit.** Read 3 bytes.
- All opcodes and the 6 wait clocks in DESIGN.md are right.

## Documents

| Part | Title | Revision | Date | Pages |
|---|---|---|---|---|
| IS66WVS16M8FBLL-104NLI | IS66/67WVS16M8FALL/BLL, 128Mb SerialRAM, 1.8V/3.0V, 104 MHz, SPI & QPI protocol | Rev. A | 01/16/2025 | 34 |
| APS6404L-3SQR | APS6404L-3SQR QSPI PSRAM | Rev. 2.3 | Apr 30, 2020 | 24 |

Decoding the ISSI order code (p.33, p.34): F = die revision F; BLL = 3.0 V
version; 104 = 104 MHz; N = 8-pin SOIC 150 mil; L = green package;
I = -40 to +85 °C.

## Values the driver needs

### Commands (ISSI, all from Table 4.1, p.10)

S = one line, Q = four lines. "Mode" is the mode the chip is in. Addresses are
always 24 bits (p.10, p.12–17).

| Command | Opcode | SPI mode: cmd / addr / data | SPI wait clocks | SPI max MHz | QPI mode: cmd / addr / data | QPI wait clocks | QPI max MHz |
|---|---|---|---|---|---|---|---|
| Read | `03h` | S / S / S | 0 | 33 | Q / Q / Q | 4 | 84 |
| Fast read | `0Bh` | S / S / S | 8 | 104 | Q / Q / Q | 4 | 84 |
| Quad read | `EBh` | S / Q / Q | 6 | 104 | Q / Q / Q | 6 | 104 |
| Write | `02h` | S / S / S | 0 | 104 | Q / Q / Q | 0 | 104 |
| Quad write | `38h` | S / Q / Q | 0 | 104 | Q / Q / Q | 0 | 104 |
| Enter quad mode | `35h` | S / – / – | – | not given (dash) | not valid | – | – |
| Exit quad mode | `F5h` | not valid | – | – | Q / – / – | – | 104 |
| Reset enable | `66h` | S / – / – | – | 104 | Q / – / – | – | 104 |
| Reset | `99h` | S / – / – | – | 104 | Q / – / – | – | 104 |
| Burst length toggle (wrap 1024 / wrap 32) | `C0h` | S / – / – | – | 104 | Q / – / – | – | 104 |
| Read ID | `9Fh` | S / S (24 clocks, value ignored) / S | 0 | 104 | Q / none / Q | 6 | 104 |
| Deep power-down entry | `B9h` | S / – / – | – | 104 | Q / – / – | – | 104 |

There is no mode register command. The only register is the read-only 64-bit
ID (p.25).

### Everything else (ISSI)

| Item | Value | Page | Note |
|---|---|---|---|
| Power-up wait | 150 µs minimum, from VDD reaching its minimum (2.7 V) | 9, 26 | |
| Reset needed after power-up? | Not required | 9 | The substitute does require it |
| Mode after power-up | SPI | 10 | |
| Burst type after power-up | Wrap inside 1024 bytes | 2, 10, 20 | There is no linear mode |
| Before the first command | CE# high for at least one clock pulse | 10 | Wording is loose; see "Not found or unclear" |
| `EBh` wait clocks in QPI mode | 6, fixed | 10, 16 | Does not depend on frequency. The count belongs to the opcode |
| `0Bh` / `03h` wait clocks in QPI mode | 4, fixed, up to 84 MHz | 10, 16 | Legal at 24 and 48 MHz; saves 2 clocks per read |
| Quad write wait clocks | 0 | 10, 17 | `02h` and `38h` do the same thing in QPI mode |
| Address | A23–A0, byte address | 10 | One CE# covers all 16 MB |
| Smallest transfer | 1 byte | 3 | |
| Internal build | Two 64 Mb dies sharing CLK, CE# and SIO | 2, 3, 8 | No die-select command or pin |
| Die boundary | A burst must not cross from one die to the other | 2, 8 | At `800000h` (derived: half of 16 MB). It is also a page boundary, so the page rule covers it |
| Page size | 1024 bytes | 2, 10 | |
| Page crossing | Never possible, at any clock rate | 2, 10 | A burst that reaches the page end wraps to the start of the same page. No error is signalled |
| Wrap 32 option | `C0h` toggles between 1024 and 32 | 20 | It is a toggle, so the state is not known from sending it. Never send it |
| CE# low, maximum (tCEM) | **4 µs up to 85 °C**; 1 µs up to 105 °C | 29 | The board part is the 85 °C grade, so 4 µs applies |
| CE# high between commands (tCPH) | 1 clock period minimum | 29 | 41.7 ns at 24 MHz (4 ticks); 20.8 ns at 48 MHz (2 ticks) |
| CE# low to first rising clock edge (tCSP) | 3 ns minimum | 29, 30 | |
| Last rising clock edge to CE# high (tHD) | 2 ns minimum | 11, 29, 30 | For writes and commands. Reads need longer; see the read section |
| Input setup (tSP) | 2.5 ns minimum | 29, 30 | |
| Input hold (tHD) | 2 ns minimum | 29, 30 | |
| Edge that samples inputs | Rising | 16, 17, 30 | |
| Edge that changes outputs | Falling | 12, 16, 29, 30 | |
| Clock fall to data valid (tACLK) | 7 ns maximum; no minimum given | 29 | |
| Data hold after clock fall (tOH) | 1.5 ns minimum | 29 | |
| CE# high to outputs off (tHZ) | 7 ns maximum; no minimum given | 29 | |
| Clock duty | 45 to 55 % | 29 | |
| Clock slew | 0.5 V/ns minimum | 29 | |
| Shortest clock period | 10 ns (listed for 104 MHz); 30 ns (listed for 33 MHz) | 29 | 10 ns is really 100 MHz; does not matter here |
| Highest clock at 3.3 V | 104 MHz (`EBh`, writes); 84 MHz (`0Bh`/`03h` in QPI); 33 MHz (`03h` in SPI) | 10, 34 | 3.0 V and 1.8 V versions have the same limits |
| Supply, BLL version | 2.7 to 3.6 V, typical 3.0 V | 26, 27 | 3.3 V is in range. No extra 3.3 V limit is given |
| Supply, ALL version | 1.65 to 1.95 V | 26, 27 | Must not be fitted on this board |
| Input low / high level, 3 V | max 0.3 VCC / min 0.7 VCC | 27 | 0.99 V / 2.31 V at 3.3 V |
| Output low / high level | max 0.2 VCC / min 0.8 VCC at 0.2 mA | 27 | |
| Output drive | 50 Ω | 2, 10 | Fixed, no command to change it |
| Test load for the timing values | 30 pF maximum | 28 | |
| Pin capacitance | CE#, CLK 12 pF max; SIO 16 pF max | 28 | High because of the two dies |
| Bit order on four lines | SIO3 = bits 7 and 3; SIO2 = 6 and 2; SIO1 = 5 and 1; SIO0 = 4 and 0 | 13, 14 | |
| Nibble order | High nibble first, for opcode, address and data | 13, 14, 16, 17 | Address goes 23:20 first |
| One-line mode pins | SIO0 is the chip's input, SIO1 its output; most significant bit first | 7, 12 | SIO2 and SIO3 have no job in this mode |
| ID byte 0 | `9Dh` (ISSI) | 18, 25 | |
| ID byte 1 | `5Dh` = passed test; `55h` = not passed | 18, 25 | |
| ID byte 2, top 3 bits | `100` = 128 Mb (`011` = 64 Mb) | 25 | So byte 2 is `80h`–`9Fh`; the lower 5 bits are reserved |
| ID bytes 2 (rest) to 7 | Reserved, no expected value | 25 | |
| ID length | 8 bytes, then repeats from byte 0 | 18, 25 | |
| Software reset result | Back to SPI standby | 19 | `99h` must be the next command after `66h` |
| Wait after software reset | **Not given** | – | Substitute: 50 ns |
| Deep power-down exit | CE# low at least 200 ns, then wait up to 150 µs | 24 | Never send `B9h` and this is not needed |
| Active current | 15 mA max (QPI, 104 MHz); 8 mA max (SPI, 33 MHz) | 3, 27 | Per chip, output load not counted. No value for 24 or 48 MHz QPI |
| Standby current, 3 V version | 300 µA typical; 400 µA max at 85 °C | 27 | Per chip |
| Deep power-down current, 3 V version | 60 µA max at 85 °C | 27 | |

Power for the estimate (**derived**): one chip active all the time and the other
in standby is at most 15.4 mA, or 51 mW at 3.3 V. This is an upper bound for
the chips; the current to charge the bus wires is extra.

### Burst length against clock rate (derived)

A read of N bytes takes 14 + 2N clocks. A write takes 8 + 2N clocks. The
"largest" columns use DESIGN's limit of 336 ticks (3.5 µs) and ignore the few
ticks of CE# setup and tail.

| `div` | Clock | 32-byte read | 32-byte write | Largest read | Largest write |
|---|---|---|---|---|---|
| 1 | 48 MHz | 1.63 µs | 1.50 µs | 77 bytes | 80 bytes |
| 2 | 24 MHz | 3.25 µs | 3.00 µs | 35 bytes | 38 bytes |
| 3 | 16 MHz | **4.88 µs, too long** | **4.50 µs, too long** | 21 bytes | 24 bytes |
| 4 | 12 MHz | **6.50 µs, too long** | **6.00 µs, too long** | 14 bytes | 17 bytes |

At `div` = 11 or more, not even a 1-byte read fits.

### When to sample read data (derived)

Take the falling edge at the memory pin as time 0. In the worst case, data is
good from 7 ns until 1.5 ns after the next falling edge. One FPGA tick is
10.42 ns. `rd_phase` counts ticks after the rising edge, as in DESIGN 5.2.

D is the round trip that the memory datasheet cannot give: FPGA clock output
delay + trace + data trace back + FPGA input delay (and input setup).

| Clock | `rd_phase` | Sample point after the falling edge | Works if D is |
|---|---|---|---|
| 24 MHz | 0 (rising edge) | 20.8 ns | up to 13.8 ns |
| 24 MHz | **1** | 31.3 ns | **up to 24.2 ns** |
| 24 MHz | 2 (next falling edge) | 41.7 ns | up to 34.7 ns |
| 48 MHz | 0 (rising edge) | 10.4 ns | up to 3.4 ns: too tight |
| 48 MHz | **1** (next falling edge) | 20.8 ns | **up to 13.8 ns** |
| 48 MHz | 2 | 31.3 ns | 8.9 to 24.2 ns |

- **24 MHz: use 1.** It is near the middle of the window.
- **48 MHz: start with 1.** Try 2 if the bench shows errors. The good window is
  15.3 ns wide, longer than one tick, so in theory at least one setting works.
- D must come from the Vivado timing report plus the board, or from a bench
  sweep. Do not treat the 48 MHz setting as proven until then.

For writes, change the data on the falling edge. That leaves 10.4 ns before and
after the rising edge at 48 MHz, against needs of 2.5 ns and 2 ns.

## Start-up sequence

Safe when the chip is freshly powered, and also when only the FPGA was
reconfigured and the chip is still in quad mode. Run it at **24 MHz** whatever
the later clock rate: slower makes the ID read too long, and 48 MHz is above the
substitute's 33 MHz limit for Read ID.

1. Both CE# high, CLK low. Wait at least 150 µs (DESIGN's 200 µs is fine).
2. With both CE# still high, give one clock pulse (p.10 asks for CE# high for a
   clock pulse before any operation).
3. Send `F5h` on four lines, 2 clocks. A chip in quad mode goes back to SPI. A
   chip in SPI mode sees 2 clocks of an unfinished command.
4. CE# high for at least 1 clock period. Do this after **every** command below.
5. Send `66h` on SIO0 only, 8 clocks. SIO1–SIO3 not driven.
6. Send `99h` on SIO0 only, 8 clocks. Nothing may come between steps 5 and 6 on
   that chip (p.19).
7. Wait. ISSI gives no number. DESIGN's 100 µs is far above the substitute's
   50 ns; using 200 µs again would also cover a full power-up time.
8. Send `9Fh` on SIO0, then 24 address clocks (any value), then read **3 bytes**
   on SIO1. This is 56 clocks, 2.33 µs. All 8 bytes would be 96 clocks, 4.00 µs
   plus CE# setup, which is over the limit.
9. Check byte 0 = `9Dh` and byte 1 = `5Dh`. Record byte 2.
10. If the check fails, repeat from step 3 a few times, then mark the chip bad.
11. Send `35h` on SIO0, 8 clocks. The chip is now in quad mode.
12. Do steps 3 to 11 for each chip.
13. Before raising `init_done`: write and read back a test pattern on each chip,
    in quad mode, in both halves (below and above `800000h`).

If all 8 ID bytes are wanted from the ISSI part, read them after step 11 in quad
mode: `9Fh` on four lines, 6 wait clocks, no address, 16 data clocks. That is 24
clocks, 1 µs (p.18). The substitute cannot do this.

**Good chip or missing chip.** Accept only an exact `9Dh 5Dh`. Do not test for
"all ones means missing": in SPI mode the ID comes back on SIO1, and only SIO2
and SIO3 have pull-ups. With no chip, SIO1 floats and can read as anything. Turn
on the FPGA's own pull-up on SIO0 and SIO1 to make a missing chip read `FFh`.
In quad mode a missing chip gives ones on SIO2 and SIO3 only.

**In-band reset is not available.** The datasheet describes a reset made with
four CE# pulses, but says only the "option R" part has it (p.21), and the order
codes show no R (p.33, p.34).

## Read and write transfers in four-line mode

Clock n means the nth rising edge after CE# goes low, counting from 0. CLK idles
low. The FPGA changes its outputs on falling edges.

### Write, `38h`, N bytes (p.17)

| Clock | SIO[3:0] | Driven by |
|---|---|---|
| before 0 | CE# low at least 3 ns before clock 0; first nibble already on the lines | FPGA |
| 0, 1 | `3`, `8` | FPGA |
| 2–7 | address 23:20, 19:16, 15:12, 11:8, 7:4, 3:0 | FPGA |
| 8, 9 | byte 0: bits 7:4, then 3:0 | FPGA |
| … | two clocks per byte | FPGA |
| 7 + 2N | last nibble | FPGA |
| after | CE# high at least 2 ns after the last rising edge, and before another rising edge | FPGA |

Total 8 + 2N clocks. 32 bytes = 72 clocks.

### Read, `EBh`, N bytes (p.16)

| Clock | SIO[3:0] | Driven by |
|---|---|---|
| 0, 1 | `E`, `B` | FPGA |
| 2–7 | address, high nibble first | FPGA |
| falling edge after 7 | FPGA stops driving | – |
| 8–13 | 6 wait clocks, lines not driven | nobody |
| falling edge after 13 | chip starts to drive byte 0, bits 7:4; valid within 7 ns | chip |
| 14, 15 | byte 0: bits 7:4, then 3:0 | chip |
| … | two clocks per byte | chip |
| 13 + 2N | last nibble | chip |
| after | CE# high only **after the last nibble has been captured**, including `rd_phase` | FPGA |

Total 14 + 2N clocks. 32 bytes = 78 clocks.

- The outputs may switch off as soon as CE# rises, because tHZ has no minimum.
  So hold CE# low until the last capture.
- No extra rising edge may occur before CE# goes high.
- With `0Bh` instead of `EBh`: 4 wait clocks (8–11), data from clock 12, total
  12 + 2N.

After either transfer CE# stays high for at least one clock period.

## Compared with DESIGN.md

**Must change**

- DESIGN 1 and 4.4 say one chip select, 16 MB, `addr[23:0]`; the board has two
  chips with one CE# each, and each is 16 MB with a 24-bit address (p.10).
  The chip needs selecting: `cs_n[1:0]` and one more address bit, or a separate
  chip number. The pin-check top and the XDC already have `buf_cs_n[1:0]`. Total
  is 32 MB, so `RING_AW` can be 25. **Change.**
- DESIGN 5.2 says `BURST_MAX` = 32 and `div` can be anything; the datasheet
  limit of 4 µs (p.29) means 32 bytes only fits at `div` 1 or 2. Limit `div`, or
  shorten bursts as `div` grows: (14 + 2 × len) × 2 × `div` ≤ `TCEM_CLKS`.
  **Change.**
- DESIGN 5.2 says "read ID and keep the bytes", no count; 8 bytes in SPI mode at
  24 MHz takes 4.00 µs plus setup, over the 4 µs limit (p.18, p.29). Say 3
  bytes. **Change.**
- DESIGN 4.4 says `done` comes when chip select is high and the next burst may
  be granted; the datasheet needs CE# high for 1 clock period (p.29). `done`
  must wait 2 × `div` ticks after CE# rises. **Add the number.**
- DESIGN 5.2 does not say what counts as a good ID; expect `9Dh 5Dh` (p.18,
  p.25). **Add.**

**Confirmed**

- DESIGN 4.4 says a burst never crosses 1024 bytes; the datasheet has a 1024-byte
  page that always wraps (p.2, p.10). No change. A breach overwrites or reads the
  start of the same page without any error, so the check in the model matters.
- DESIGN 4.4 says `len` is 1 to `BURST_MAX`; 1 byte is the smallest transfer
  (p.3). No change.
- DESIGN 5.2 says wait 200 µs, 11 says 150 µs; datasheet says 150 µs (p.9). No
  change.
- DESIGN 5.2 start-up order `F5h`, `66h`, `99h`, ID, `35h`; all commands are
  valid in the modes used (p.10), and reset ends in SPI mode (p.19). No change to
  the order. State that `66h`, `99h`, `9Fh` and `35h` go on one line.
- DESIGN 5.2 says wait 100 µs after reset; the datasheet gives no number. Keep
  100 µs or more.
- DESIGN 5.2 write `38h`, 24-bit address, data, no wait clocks; the same on p.10
  and p.17. No change.
- DESIGN 5.2 read `EBh` with 6 wait clocks; the same on p.10 and p.16. No change.
- DESIGN 5.2 default `div` 2 (24 MHz); allowed up to 104 MHz (p.10), so 48 MHz is
  allowed too. No change.
- DESIGN 5.2 default `rd_phase` 1; right for 24 MHz from p.29 values (derived
  above), and the best first guess at 48 MHz. No change.
- DESIGN 5.2 `TCEM_CLKS` 336 = 3.5 µs, 11 says limit 4 µs; datasheet says 4 µs up
  to 85 °C (p.29). No change.
- DESIGN 11 opcodes `35h` `F5h` `66h` `99h` `9Fh` `38h` `EBh`; all the same on
  p.10. Mark as checked.
- DESIGN 11 says no burst across 8 MB; the datasheet forbids crossing dies (p.2,
  p.8). Mark as checked; the 1024 rule already covers it.
- DESIGN 11 read timing "found on the bench"; the datasheet now gives the window,
  but D still needs the timing report or the bench. Keep the bench step.

## Two chips on one bus

- Never have both CE# low during a read, or both chips drive the lines.
- An unselected chip's outputs are off within 7 ns of CE# going high (p.29).
  One full clock period of CE# high (20.8 ns at 48 MHz) covers this. The next
  chip cannot drive until well into its own read, so chips can alternate
  without extra idle time.
- The page rule also stops a burst running from chip 0 into chip 1.
- Mode is kept per chip. Each chip needs its own start-up.
- Keep CLK low when idle. Every command figure starts with CLK low (p.12–20).
  The datasheet does not describe an idle-high clock.
- Loading (derived): the chip that drives sees the other chip's 16 pF (p.28)
  plus the FPGA pin plus the traces. The timing is specified with up to 30 pF
  (p.28), so there is little room left. This matters at 48 MHz.
- CLK drives up to 24 pF of chip inputs (p.28) and needs at least 0.5 V/ns
  (p.29). Check the FPGA drive and slew settings for CLK.
- tCEM is per chip. The 4 µs limit applies to each chip's own CE#.

## Substitute part APS6404L

Only the differences. The pinout is the same (p.6, A p.4), and the SN version has
the same 150 mil 8-pin package type (A p.4, A p.7). Read `EBh` with 6 wait clocks
and write `38h` are the same (A p.9, A p.16, A p.17).

| Item | ISSI | APS6404L-3SQR | Page |
|---|---|---|---|
| Size | 16 MB | **8 MB**, address A22–A0 | A p.9 |
| Two chips together | 32 MB | 16 MB | derived |
| ID bytes | `9D 5D`, density `100` | **`0D 5D`**, density `010` | A p.15 |
| Read ID in quad mode | yes | **no** | A p.9 |
| Read ID max clock | 104 MHz | **33 MHz** | A p.9 |
| Reset after power-up | not required | **required** | A p.8 |
| Wait after reset | not given | 50 ns minimum | A p.23 |
| Lines during the power-up wait | not stated | CLK low, CE# high (within 200 mV of VDD), SIO low | A p.8 |
| Page crossing | wraps | linear by default: crosses, once per burst, up to 84 MHz | A p.9, A p.11 |
| `C0h` toggles | wrap 1024 / wrap 32 | linear / wrap 32 | A p.11 |
| CE# low maximum | 4 µs (85 °C) | 8 µs standard grade; 4 µs extended grade | A p.23 |
| CE# high minimum | 1 clock period | 18 ns | A p.23 |
| CE# setup / hold | 3 / 2 ns | 2.5 / 3.0 ns | A p.23 |
| Input setup / hold | 2.5 / 2 ns | 2 / 2 ns | A p.23 |
| Clock fall to data | 7 ns max | 2 to 5.5 ns | A p.23 |
| Data hold | 1.5 ns | 1.5 ns (same) | A p.23 |
| Outputs off | 7 ns max | 5.5 ns max | A p.23 |
| Max clock at 3.3 V, `EBh` and write | 104 MHz | 109 MHz in wrap 32; 84 MHz linear | A p.9, A p.23 |
| `0Bh` in quad mode | 84 MHz, 4 waits | 66 MHz, 4 waits | A p.9 |
| `03h` in quad mode | yes | no | A p.9 |
| Deep power-down, in-band reset | `B9h`; option R | not in the datasheet | – |
| Input low / high level | 0.3 / 0.7 VCC | **max 0.4 V / min VDD - 0.4 V** | A p.22 |
| Load | 30 pF test load | **15 pF system maximum** | A p.20, A p.23 |
| Pin capacitance | 12 / 16 pF | 6 / 8 pF | A p.20 |
| Clock edges | 0.5 V/ns minimum | rise or fall 1.5 ns max (20–80 %) | A p.23 |
| Active current | 15 mA max | 7 mA max | A p.22 |
| Standby current | 400 µA max (85 °C) | 250 µA max standard grade; 140 µA max at room temperature | A p.22 |

What this means for one driver that handles both:

- 24 and 48 MHz are both allowed. The burst rules made for the ISSI part are also
  safe here.
- Tell the parts apart by ID byte 0, and set the ring size from it.
- The 15 pF load limit is hard to meet with two chips on the bus: the other chip
  alone can add 8 pF. Check this before using 48 MHz.
- The board's pull-ups hold SIO2, SIO3 high while the datasheet wants SIO low
  during the 150 µs after power-up. Whether this matters is not stated. The
  required reset comes afterwards in any case.
- The input levels are tighter. Check the FPGA's output levels against them.

## Not found or unclear

ISSI:

- **Wait after software reset**: no value.
- **What a chip in SPI mode does with the 2 clocks of a four-line `F5h`**: not
  stated. The start-up relies on CE# high dropping an unfinished command. The
  ID check and the retry cover this.
- **Whether reset puts the wrap setting back to 1024**: it says reset returns to
  SPI standby, the power-up mode (p.19). It does not mention burst length.
  Never sending `C0h` avoids the question.
- **Whether memory contents survive a software reset**: not stated. Do not count
  on old ring data after the FPGA is reconfigured.
- **"One clock pulse of CE# HIGH"** (p.10, p.11): could mean a length of time or
  a real clock edge. Figure 4.1 shows a standard part ending a command with CLK
  stopped low, and only the "optional device" needs one more clock (p.11). The
  extra pulse in start-up step 2 covers the other reading for the first command.
- **In-band reset**: p.3 says the part has it; p.21 says only option R does.
  Treat it as missing.
- **Which die answers Read ID, and whether both could answer**: not stated. The
  density code for 128 Mb is in the table (p.25), but check byte 2 on the bench
  before making it a pass/fail test.
- **Current with a selected-off chip while CLK and SIO toggle**: not given. The
  standby value is for CE# high with inputs at GND or VCC (p.27).
- **Active current at 24 or 48 MHz in quad mode**: not given.
- **CE# hold time**: no separate symbol. The text and Figure 7.2 use tHD, 2 ns
  (p.11, p.30).
- **Label slips in the timing table** (p.29): "clock low width" is called tCH and
  "clock high width" tCL, opposite to Figure 7.2. Both have the same limits, so
  nothing changes. The figures call output hold tKOH; the table calls it tOH.
- **Sharing the bus with a second chip**: no section on it. The section above
  follows from tHZ and the capacitance values.

Not in either datasheet:

- The round trip D, the FPGA pin capacitance and the trace capacitance.
- Whether SIO0, SIO1 or CLK have pulls on the board. The task notes list pull-ups
  only on CE#, SIO2 and SIO3.
- APS6404L: what happens to address bit 23. Treat it as must be 0.
