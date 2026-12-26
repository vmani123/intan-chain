# MMC5983MA facts for the FPGA sensor reader

Every page was read as a rendered image, not only as extracted text.
"(p n)" is the datasheet page. **Choice** marks a decision made here, not a
datasheet fact. Nothing here has been tried on hardware.

## Document

- Title: "±8 Gauss, High Performance 3-axis Magnetic Sensor, MMC5983MA", MEMSIC
- Revision: Rev A
- Formal release date: 4/3/2019 (printed on every page)
- Pages: 20
- File: `DATASHEETS/rev1/mag_mmc5983ma/MMC5983MA_RevA.pdf`

## SPI protocol

| Item | Value | Page |
|---|---|---|
| Clock idle level | High while chip select is high | 5 |
| Clock mode | Mode 3 (CPOL 1, CPHA 1): data changes on the falling edge, is captured on the rising edge. The datasheet draws and describes the waveform; it does not use the word "mode", and does not say mode 0 works | 4, 5 |
| Maximum clock | 10 MHz (100 ns minimum cycle). 1 MHz is fine; no minimum rate given | 4 |
| First byte | bit 7 = read (1) / write (0); bit 6 = don't care; bits 5:0 = register address | 5–7 |
| First byte, read | `0x80 \| address` | 5, 6 |
| First byte, write | `address` | 5, 7 |
| Bit order | Most significant bit first, address and data | 5–7 |
| Length | 16 clocks for one register, plus 8 clocks per further byte | 5–7 |
| Read data | Chip drives SDO from the start of the 9th bit | 5 |
| Burst | Multi-byte read and write both exist in SPI | 6, 7 |
| Address auto-increment | Stated in words only for I2C ("numerically sequential registers", pointer moves on by itself). The SPI pages show further data bytes but do not say which register they come from | 17; 6, 7 |
| Chip select setup (CS low to first falling clock edge) | 6 ns min | 4 |
| Chip select hold (last rising clock edge to CS high) | 8 ns min | 4 |
| Chip select minimum high time | Not given | — |
| Data-in setup / hold around the rising edge | 5 ns / 15 ns min | 4 |
| Data-out valid after the falling edge | 50 ns max | 4 |
| Data-out hold / release after CS high | 9 ns min / 50 ns max | 4 |
| I2C or SPI choice | By the SPI_CS pin only: active low for SPI, tied to VDDIO for I2C. No register to disable I2C is documented | 9, 11, 13–16 |
| 3-wire SPI | Register `0x0C` bit 6 (Spi_3w) = 1. Reset value 0, so 4-wire is the default | 8, 16 |
| Input levels | High ≥ 0.7 × VDDIO, low ≤ 0.3 × VDDIO | 3 |
| Supply range | VDD and VDDIO 2.8–3.6 V (3.3 V is inside; 3.6 V is also the absolute maximum) | 2, 9 |

All SPI timing is specified at VIO = 3.0 V and comes from characterisation, not
production test (p 4).

## Register map

This is the complete documented map (p 13). Registers `0x0D`–`0x2E` and
`0x30`–`0x3F` are not described.

| Address | Name | Access | Reset value | Bits that matter | Page |
|---|---|---|---|---|---|
| `0x00` | Xout0 | R | not given | X[17:10] | 13 |
| `0x01` | Xout1 | R | not given | X[9:2] | 13 |
| `0x02` | Yout0 | R | not given | Y[17:10] | 13 |
| `0x03` | Yout1 | R | not given | Y[9:2] | 13 |
| `0x04` | Zout0 | R | not given | Z[17:10] | 13, 14 |
| `0x05` | Zout1 | R | not given | Z[9:2] | 13, 14 |
| `0x06` | XYZout2 | R | not given | 7:6 X[1:0], 5:4 Y[1:0], 3:2 Z[1:0], 1:0 read 0 | 13, 14 |
| `0x07` | Tout | R | not given | Temperature, 8 bits | 14 |
| `0x08` | Status | R/W | `0x00` | 0 Meas_M_Done, 1 Meas_T_Done, 4 OTP_Rd_Done; 7:5 and 3:2 reserved | 14 |
| `0x09` | Internal control 0 | **W only** | `0x00` | 0 TM_M, 1 TM_T, 2 INT_meas_done_en, 3 Set, 4 Reset, 5 Auto_SR_en, 6 OTP Read, 7 reserved | 14, 15 |
| `0x0A` | Internal control 1 | **W only** | `0x00` | 1:0 BW, 2 X-inhibit, 4:3 YZ-inhibit, 6:5 reserved, 7 SW_RST | 15 |
| `0x0B` | Internal control 2 | **W only** | `0x00` | 2:0 Cm_freq, 3 Cmm_en, 6:4 Prd_set, 7 En_prd_set | 15, 16 |
| `0x0C` | Internal control 3 | **W only** | `0x00` | 1 St_enp, 2 St_enm, 6 Spi_3w; 0, 5:3 and 7 reserved | 16 |
| `0x2F` | Product ID 1 | R | `0x30` | Identity | 16 |

All four control registers are write-only. The FPGA cannot check them by reading
them back, and every write replaces the whole byte. The only proof that the
set-up worked is the identity byte, INT edges and sensible data.

**Bits that clear themselves:** TM_M, TM_T, Set, Reset, OTP Read (p 14, 15).
SW_RST clears all registers (p 15); the datasheet does not separately say that
SW_RST itself self-clears. INT_meas_done_en, Auto_SR_en, BW, Cm_freq, Cmm_en,
Prd_set and En_prd_set are not described as self-clearing.

**Do not set:** `0x09` bit 7; `0x0A` bits 6:5; `0x0C` bits 7, 5:3, 0 (reserved).
Also leave the inhibit bits (`0x0A` 4:2), the self-test coil bits (`0x0C` 2:1)
and Spi_3w (`0x0C` 6) at 0. The start-up list never writes `0x0C`.

### Bandwidth, `0x0A` bits 1:0

| BW | Measurement time (p 15) | Bandwidth (p 15) | Max output rate (p 2) | RMS noise, typ (p 2) |
|---|---|---|---|---|
| 00 | 8 ms | 100 Hz | 50 Hz | 0.4 mG |
| 01 | 4 ms | 200 Hz | 100 Hz | 0.6 mG |
| 10 | 2 ms | 400 Hz | 225 Hz | 0.8 mG |
| 11 | 0.5 ms | 800 Hz | 580 Hz, or 1,000 Hz with Cm_freq 111 | 1.2 mG |

### Continuous rate, `0x0B` bits 2:0 (p 16)

| Cm_freq | Rate, typical | Bandwidth named beside the code |
|---|---|---|
| 000 | Off | — |
| 001 | 1 Hz | none (table assumes BW 00) |
| 010 | 10 Hz | none (table assumes BW 00) |
| 011 | 20 Hz | none (table assumes BW 00) |
| 100 | 50 Hz | none (table assumes BW 00) |
| 101 | 100 Hz | none (table assumes BW 00) |
| 110 | 200 Hz | BW 01 |
| 111 | 1,000 Hz | BW 11 |

- Continuous mode needs Cmm_en = 1 **and** a non-zero Cm_freq (p 16).
- Single measurement: write TM_M = 1 to `0x09` (p 14).
- There is no other list of allowed combinations.

**The datasheet disagrees with itself.** Page 16 pairs 100 Hz with BW 00 and
200 Hz with BW 01. Page 2 limits BW 00 to 50 Hz and BW 01 to 100 Hz. Page 12
also gives BW 00 as 10 ms per measurement, against 8 ms on page 15.

| Target | `0x0A` | `0x0B`, no periodic SET | `0x0B`, SET every 100 readings | Why |
|---|---|---|---|---|
| 100 Hz | `0x01` (BW 01) | `0x0D` | `0xBD` | **Choice.** 4 ms fits easily in 10 ms, and it meets the page 2 limit. BW 00 would leave little or no margin |
| 200 Hz | `0x01` (BW 01) | `0x0E` | `0xBE` | The pairing page 16 names. Above the page 2 limit; if the measured rate is low, try BW 10 (`0x02`), which page 2 allows to 225 Hz |

Measure the real rate on the bench from the tick count between INT edges.

### SET, RESET and offset

- SET and RESET pulse a large current through an on-chip coil for 500 ns
  (p 15). They re-align the sensor film, in opposite directions, and so flip the
  sign of the response (p 10, 18).
- SET restores the sensor after a field above about 10 G (p 2, 10). It also
  removes residual magnetisation (p 1).
- The axis directions in the datasheet hold after a SET (p 9). After a RESET the
  sign is inverted (p 18). **Never leave the chip in the RESET state.**
- RESET can be skipped for most uses (p 18).
- Auto_SR_en, `0x09` bit 5: "automatic set/reset" (p 15). No more detail given.
- Periodic SET: En_prd_set (`0x0B` bit 7) needs Auto_SR_en **and** Cmm_en set
  (p 16). Prd_set (`0x0B` 6:4) sets how many measurements between SETs:

| Prd_set | 000 | 001 | 010 | 011 | 100 | 101 | 110 | 111 |
|---|---|---|---|---|---|---|---|---|
| Measurements | 1 | 25 | 75 | 100 | 250 | 500 | 1,000 | 2,000 |

- The zero-field reading can be off by ±0.5 G (p 2), about the size of the
  Earth's field. The documented cure is SET, measure (+H + offset), RESET,
  measure (−H + offset), then half the difference (p 18). A fixed start-up list
  cannot do that arithmetic, so the PC must remove the offset.
- **Choice** for an FPGA with no processor: one SET at start-up, then periodic
  SET every 100 measurements (1 s at 100 Hz, 0.5 s at 200 Hz), so the chip
  recovers from a magnet without help. If the coil pulse shows up in the EMG,
  use a longer period, or the "no periodic SET" value with `0x09` = `0x04`.

### Temperature

- Start: write TM_T = 1 to `0x09`. TM_T and TM_M may not be 1 together (p 14).
- Read: `0x07`, unsigned. Temperature ≈ −75 °C + 0.8 °C × count (p 14).
- Done: Status bit 1; its interrupt is cleared by writing 1 to that bit (p 14).
  The one INT enable covers magnetic and temperature results (p 15).
- Conversion time: not given. Use during continuous mode: not described.
- **Choice:** do not use it. It would raise extra INT edges that the reader
  would mistake for magnetic samples.

### Supply current

Typical at 3.0 V and 7 measurements per second: BW 00 450 µA, BW 01 225 µA,
BW 10 112.5 µA, BW 11 32 µA; power-down 1 µA (p 2). Current scales with
measurement rate (p 2 note 1, p 12). Scaled from that (calculated, not
datasheet values):

| Setting | Estimate |
|---|---|
| 100 Hz, BW 01 | 3.2 mA |
| 200 Hz, BW 01 | 6.4 mA |
| 200 Hz, BW 10 | 3.2 mA |
| 100 Hz, BW 00 | 6.4 mA |

No maximum is given, and the SET pulse current is not given.

## Proposed start-up list

For 100 Hz. "write A = V" is two bytes on the bus: `A`, `V`.

1. Wait 20 ms after power is good. (Power-on time 10 ms, p 15; supply rise up to 5 ms, p 2; the rest is margin.)
2. Write `0x0A` = `0x80`. Software reset.
3. Wait 15 ms. (10 ms needed, p 15; margin is a choice.)
4. Read `0x2F`, expect `0x30`. Bus: `0xAF`, then one byte read. This is `mag_id`.
5. Write `0x09` = `0x08`. One SET.
6. Wait 1 ms. (The pulse is 500 ns, p 15. No recovery time is given; 1 ms is a choice.)
7. Write `0x0A` = `0x01`. BW 01, all axes on.
8. Write `0x08` = `0x03`. Clear any old done interrupts.
9. Write `0x09` = `0x24`. Auto_SR_en + INT_meas_done_en.
10. Write `0x0B` = `0xBD`. Periodic SET every 100, continuous on, 100 Hz. **For 200 Hz write `0xBE`.** Must be last: it starts sampling.

Later writes to `0x09` must keep `0x24`. A host that asks for an extra SET must
write `0x2C`; writing `0x08` would switch the interrupt and automatic SET off.

## Per-sample sequence

INT is active high. It is high-impedance until the interrupt is enabled (p 11).

1. INT rises: store the tick as the sample time.
2. When the bus is free, `mag_cs_n` low. Send `0x80` (read from `0x00`), then
   clock in 7 bytes (registers `0x00`–`0x06`). `mag_cs_n` high.
3. `mag_cs_n` low. Send `0x08`, `0x01` (write Status, Meas_M_Done = 1), which
   clears the interrupt (p 14). `mag_cs_n` high.
4. Wait for the next rising edge.

Notes:

- **Step 3 is needed for every sample.** Writing 1 to the status bit is the only
  documented way to clear the interrupt. Reading the data is not said to clear
  it, and the datasheet does not say INT falls by itself in continuous mode.
  Without step 3, assume INT stays high and there is no second edge.
- The enable bit is not described as self-clearing, so it should not need
  writing again per sample.
- Protect against a lost clear: also start a read if INT is **still high** after
  step 3, or after a time-out of a few sample periods. An edge-only reader could
  otherwise stop for good after one missed clear.
- Bus time at 1 MHz: 64 + 16 = 80 clocks, about 80 µs plus gaps, against
  10,000 µs or 5,000 µs per sample.

## Sample layout

- First address `0x00`, 7 bytes. Stop before `0x07` (temperature, not used).

| Byte | Content |
|---|---|
| 0 | X[17:10] |
| 1 | X[9:2] |
| 2 | Y[17:10] |
| 3 | Y[9:2] |
| 4 | Z[17:10] |
| 5 | Z[9:2] |
| 6 | X[1:0], Y[1:0], Z[1:0], 0, 0 (X in bits 7:6) |

- Number format: unsigned, with zero field at mid-scale (offset binary) (p 2, 13, 14). Not two's complement.
- 18-bit: `x = b0<<10 | b1<<2 | b6>>6`; `y = b2<<10 | b3<<2 | (b6>>4 & 3)`; `z = b4<<10 | b5<<2 | (b6>>2 & 3)`.
- 16-bit: bytes 0–5 only, high byte first, bits [17:2].

| Form | Zero field (p 2) | Counts per gauss (p 2) | Per count (p 1) |
|---|---|---|---|
| 18-bit | 131,072 | 16,384 | 0.0625 mG |
| 16-bit | 32,768 | 4,096 | 0.25 mG |

- Gauss = (18-bit value − 131,072) / 16,384. Sensitivity is ±5 % typical (p 2).
- There is no 16/18-bit mode register. The 18-bit form just adds byte 6.
- **Coherence of a burst: the datasheet does not say.** No latch or shadow is
  described for the output registers. Reading right after INT makes a mix of two
  samples very unlikely, because the next result is a full period away. Timed
  reads (`mag_period` ≠ 0) lose that protection.

## Shared lines

What the datasheet says:

- Chip select high is the I2C selection (p 9, 11). So while deselected, this
  chip is in I2C mode on the same two wires, at address `0110000` (first byte
  `0x60` write, `0x61` read) (p 9, 17).
- An I2C start is data falling while clock is high; a stop is data rising while
  clock is high (p 17).
- I2C is specified only to 400 kHz (p 3).
- SCK is "stopped high when CS is high (no transmission)" (p 5).

What it does **not** say: anything about sharing the bus with another SPI chip,
tolerating clock or data activity while deselected, or ignoring a 1 MHz clock in
I2C mode. The last point above describes a bus with no other traffic.

So yes: a transfer to the motion sensor **can** be mistaken for an I2C start if
the data line falls while the clock is high. If a byte that looks like
`0x60`/`0x61` followed, the chip could pull the shared data line low against the
FPGA output (acknowledge), and could accept a register write.

It is avoidable. **Choice**, rules for the bus engine:

1. Never change `sens_mosi` while `sens_sclk` is high, for either device, including between transfers and around chip-select edges.
2. Idle: clock high, `sens_mosi` held at its last value. Do not return it to 0 or 1.
3. Put out the first bit only after the first falling clock edge.
4. Change `sens_mosi` a few ticks (say 4 of 48) **after** the falling edge, not in the same tick, so pin or trace skew cannot create a false start.

With these rules no start condition can appear. The motion sensor must then also
run in mode 3; its text extract lists "Mode 0 and Mode 3" as the default setting
(to be confirmed in the IMU notes).

Pins before the FPGA is configured are not controlled by these rules. The
software reset in step 2 covers any register changed then.

## Compared with DESIGN.md

DESIGN 5.6 and 11 give almost no magnetometer numbers: they point to
`sens_script.svh`, which does not exist yet.

- DESIGN 5.6 says each device has set-up writes and **one read descriptor**; datasheet says the interrupt is cleared by writing `0x01` to `0x08` (p 14). **Must change:** add a write after each read, per device.
- DESIGN 5.6 says `mag_period` = 0 reads on the interrupt line; datasheet supports this, INT active high (p 11, 15). **Must change:** add recovery when INT is stuck high.
- DESIGN 5.6 does not give the clock polarity; datasheet says mode 3, idle high (p 4, 5). **Must change:** state mode 3 and the data-line rules above.
- DESIGN 5.6 says the chips share clock and data-out with separate selects and "the two devices never overlap"; datasheet says a deselected chip is in I2C mode (p 9, 11). **Must change:** not overlapping is not enough; add the rules above.
- DESIGN 5.6 says the set-up list is register **writes**; datasheet needs waits (10 ms after reset, p 15) and an identity read. **Must change:** the list needs wait and read entries.
- DESIGN 5.6 says `mag_id` is read during set-up, with no expected value; datasheet says `0x30` at `0x2F` (p 16). **Add the value.**
- DESIGN 5.6 says the pass-through can read any sensor register; datasheet says `0x09`–`0x0C` are write-only (p 14–16). **Must change:** note this, and that writes to `0x09` must keep `0x24`.
- DESIGN 5.6 has `mag_int` as a plain input; datasheet says high-impedance until enabled (p 11). The line for it in `hdemg_rev1_pins.xdc` has no pull. **Must change:** add a pull-down in the constraints (unless the board has one) and ignore INT until set-up is done.
- DESIGN 5.6 says bus clock 1 MHz (`SCLK_DIV` = 48); datasheet says up to 10 MHz (p 4). No change.
- DESIGN 5.6 has 8-bit `pt_reg`; datasheet has a 6-bit address and bit 6 ignored (p 5). All documented addresses fit. No change.
- DESIGN 3 says the SENSOR payload is the bytes in bus order; that gives 7 bytes here, high byte first, padded to 8. No format change; **add the layout**, since other record fields are little-endian.
- DESIGN 11 says magnetometer addresses and values are from memory; the values above replace that entry for this chip.
- DESIGN 11 has no entry for the 100/200 Hz bandwidth conflict or for the deselected-chip question. **Add both as bench checks.**

## Not found or unclear

- Whether INT falls by itself when the next continuous measurement starts. Not said.
- Whether Meas_M_Done drops between continuous measurements. The text speaks only of a new measurement "command" (p 14).
- Which bandwidth is right for 100 Hz and 200 Hz: pages 2, 12, 15 and 16 conflict.
- Whether changing BW changes the Cm_freq rates. The table only says it assumes BW 00 (p 16).
- What Auto_SR_en does when En_prd_set is 0, and whether automatic set/reset removes the offset from the output. Not said. Treat the output as still containing the offset.
- Time needed after a SET before measuring, or to recharge the CAP capacitor. Not given.
- SPI address auto-increment: shown by the drawings, stated only for I2C. Check by comparing a burst with single reads.
- Minimum chip-select high time. Not given. **Choice:** at least 1 µs.
- Behaviour with bus activity while deselected, and whether I2C can be disabled. Not given.
- Burst coherence. Not given.
- OTP_Rd_Done: reset value is listed as 0, yet it signals a good memory read at start-up (p 14). Log Status bit 4 if wanted; do not make set-up depend on it.
- Temperature conversion time, and use with continuous mode. Not given.
- Maximum supply current and SET pulse current. Not given.
- Page 18 calls the part "MMC5893VA", apparently a typing error.
