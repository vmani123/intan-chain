# ICM-42688-P facts for the FPGA sensor reader

"Page" is the datasheet page (PDF page and printed page are the same). Lines
marked **our choice** or **our reasoning** are not datasheet statements.
Register values are hexadecimal.

## Document

- Title: ICM-42688-P Datasheet, High Precision 6-Axis MEMS MotionTracking Device (TDK InvenSense)
- Number DS-000347, revision 1.2, 19 April 2020, 109 pages (pages 1, 108).
- **Early copy.** Page 1 says the part is pre-production and the specifications may change.
  - Table 4 (page 14) marks these as design expectations, not yet characterised:
    power-up time, supply ramp, pin voltage levels, interrupt pulse width,
    internal clock accuracy, external clock range.
  - SPI timing (page 16) comes from 5 parts, at 1.8 V.
  - Electrical tables are for VDD = VDDIO = 1.8 V, 25 °C unless stated. Our board uses 3.3 V, which is inside the allowed 1.71–3.6 V (page 13).

## SPI protocol

| Item | Value | Page |
|---|---|---|
| Clock modes | Mode 0 and mode 3 at reset. `DEVICE_CONFIG` bit 4 = 1 would select modes 1 and 2; leave it 0 | 63 |
| Edges | Data captured on the rising edge, changed on the falling edge | 52 |
| Maximum clock | 24 MHz. 1 MHz is fine; no minimum is given | 16, 52 |
| Bit order | Most significant bit first | 52 |
| First byte | Bit 7: 1 = read, 0 = write. Bits 6:0: register address | 52 |
| Write | Exactly 2 bytes (16 clocks). Single writes only, **no burst write** | 52 |
| Read | Address byte, then one or more data bytes. Burst read supported | 52 |
| Address auto-increment | Written down only for I2C (page 50). The SPI section offers burst reads but does not state the increment | 50, 52 |
| Clock low / high time | 17 ns min each | 16 |
| Chip select low to first clock edge | 39 ns min | 16 |
| Last rising clock edge to chip select high | 18 ns min | 16 |
| Chip select high time between transfers | **Not given** | 16 |
| Data-in setup / hold | 13 ns / 8 ns min | 16 |
| Data-out valid after falling edge | 21.5 ns max (20 pF) | 16 |
| Data-out hold | 3.5 ns min (20 pF) | 16 |
| Data-out released after chip select high | 28 ns max; the pin is then high-impedance | 16, 52 |
| 4-wire or 3-wire | 4-wire at reset. Bank 1 `7A` `INTF_CONFIG4` bit 1 (1 = 4-wire). Reset 83, so no write needed | 92 |
| Interface at power-up | The chip comes up in SPI mode | 57 |
| Turn I2C off | Bank 0 `4C` `INTF_CONFIG0` bits 1:0 = 11. Not listed as mandatory for SPI, but we should do it (see below). **10 turns SPI off: never write it** | 74 |
| I3C settings for SPI | The SPI column asks for I3C_EN = 1, SDR = 1, DDR = 1, I3C_BUS_MODE = 0. These are the reset values, so no write | 57, 92, 93 |
| Slew rate for SPI | SPI slew 5 (< 2 ns), I2C slew 0. `DRIVE_CONFIG` resets to 05, which is exactly this, so no write | 57, 63 |

**Why turn I2C off (our reasoning).** Pins 13 and 14 are also the I2C/I3C clock
and data, and chip select high is the I2C/I3C wiring (page 19). Magnetometer
traffic runs on those same pins while `imu_cs_n` is high, so the IMU could read
it as I2C and pull `sens_mosi` low. Write `4C` = 33 before the first
magnetometer access. Bits 1:0 = 11 name only I2C; the datasheet does not say
whether they also silence I3C.

## Registers the FPGA uses

Bank select is `76` `REG_BANK_SEL`, bits 2:0, reachable from every bank, reset 00
= bank 0 (page 87). Bank 0 holds everything needed for normal sampling. Bank 1:
gyroscope filters, internal timestamp, interface and pin 9 settings. Bank 2:
accelerometer anti-alias filter. Bank 4: motion features and user offsets. Bank
3 can be selected but no registers are listed for it. Pages 60–62.

| Name | Bank | Address | Reset value | Value to write | Why | Page |
|---|---|---|---|---|---|---|
| REG_BANK_SEL | all | 76 | 00 | 00 | Bank 0 | 87 |
| DEVICE_CONFIG | 0 | 11 | 00 | 01 | Bit 0 = soft reset; SPI modes 0/3 kept | 63 |
| INTF_CONFIG0 | 0 | 4C | 30 | 33 | I2C off. Bit 4 = 1 keeps samples big-endian | 73–74 |
| WHO_AM_I | 0 | 75 | 47 | read only | Identity, expect 47 | 87 |
| INT_STATUS | 0 | 2D | 10 | read only | Bit 4 reset done, bit 3 data ready. Reading clears it | 68 |
| INT_CONFIG | 0 | 14 | 00 | 03 | INT1: bit 2 = 0 pulsed, bit 1 = 1 push-pull, bit 0 = 1 active high. INT2 stays open-drain | 64 |
| INT_CONFIG0 | 0 | 63 | 00 | none | Clear rule, latched mode only | 83 |
| INT_CONFIG1 | 0 | 64 | 10 | 00 | Bit 4 must be changed to 0 for INT1/INT2 to work properly, at every rate. Use 60 at 4 kHz and above | 58, 84 |
| INT_SOURCE0 | 0 | 65 | 10 | 08 | Bit 3 = data ready to INT1. Clears bit 4 (reset done to INT1), which is on at reset | 84 |
| FSYNC_CONFIG | 0 | 62 | 10 | 00 | Stop the FSYNC flag being tagged into the temperature low bit (on at reset) | 83 |
| GYRO_CONFIG0 | 0 | 4F | 06 | 06 (1 kHz) or 07 (200 Hz) | ±2000 °/s, data rate | 76 |
| ACCEL_CONFIG0 | 0 | 50 | 06 | 06 (1 kHz) or 07 (200 Hz) | ±16 g, data rate | 77 |
| GYRO_CONFIG1 | 0 | 51 | 16 | none | 2nd-order filter. Reserved bit 4 is 1 | 78 |
| GYRO_ACCEL_CONFIG0 | 0 | 52 | 11 | none | Filter bandwidth code 1 for both | 79 |
| ACCEL_CONFIG1 | 0 | 53 | 0D | none | 2nd-order filter. Reserved bit 0 is 1 | 80 |
| PWR_MGMT0 | 0 | 4E | 00 | 0F | Gyroscope and accelerometer low-noise, temperature on | 75 |
| INTF_CONFIG1 | 0 | 4D | 91 | none, or 95 for external clock | Bit 2 = external clock required. Reserved bits 7:4 are 1001 | 74 |
| INTF_CONFIG5 | 1 | 7B | 00 | none, or 04 for external clock | Bits 2:1: 00 INT2, 01 FSYNC, 10 CLKIN | 93 |

**Whole-byte writes are safe.** Reserved bits must keep their reset values
(page 62). Every value above does that, so no read-modify-write is needed.
Exception: do not write bank 1 `0F`–`12` (gyroscope notch filter, page 89–90).
They hold factory trim that differs per chip. Also leave the self-test data
alone: bank 1 `5F`–`61` (page 91), bank 2 `3B`–`3D` (pages 94–95).

### Full-scale and data-rate codes

Value to write = (full-scale code × 20h) + rate code. Bit 4 is reserved, 0.

| Bits 7:5 | Gyroscope (page 76) | Accelerometer (page 77) |
|---|---|---|
| 000 | ±2000 °/s (reset) | ±16 g (reset) |
| 001 | ±1000 | ±8 g |
| 010 | ±500 | ±4 g |
| 011 | ±250 | ±2 g |
| 100 | ±125 | reserved |
| 101 | ±62.5 | reserved |
| 110 | ±31.25 | reserved |
| 111 | ±15.625 | reserved |

| Bits 3:0 | Rate | Gyroscope | Accelerometer |
|---|---|---|---|
| 0 | – | reserved | reserved |
| 1 | 32 kHz | yes | low-noise |
| 2 | 16 kHz | yes | low-noise |
| 3 | 8 kHz | yes | low-noise |
| 4 | 4 kHz | yes | low-noise |
| 5 | 2 kHz | yes | low-noise |
| 6 | 1 kHz (reset) | yes | low-noise |
| 7 | 200 Hz | yes | low-noise or low-power |
| 8 | 100 Hz | yes | low-noise or low-power |
| 9 | 50 Hz | yes | low-noise or low-power |
| A | 25 Hz | yes | low-noise or low-power |
| B | 12.5 Hz | yes | low-noise or low-power |
| C | 6.25 Hz | reserved | low-power only |
| D | 3.125 Hz | reserved | low-power only |
| E | 1.5625 Hz | reserved | low-power only |
| F | 500 Hz | yes | low-noise or low-power |

**500 Hz is code F, not between 1 kHz and 200 Hz.** Set both sensors to the same
rate: with different rates, the slower one has no new value on some samples (page 74).

### Filters at reset settings

Second order, bandwidth code 1, same for gyroscope and accelerometer:

| Rate | 3 dB bandwidth | Noise bandwidth | Delay at DC | Page |
|---|---|---|---|---|
| 1 kHz | 230.7 Hz | 223.7 Hz | 2.1 ms | 31, 32 |
| 200 Hz | 92.3 Hz | 89.5 Hz | 5.1 ms | 31, 32 |

- The delay matters when lining motion up with EMG: the sample describes motion
  about that long before the data-ready edge (our reasoning; the edge itself is
  not placed relative to the filter by the datasheet).
- Anti-alias filters are on at reset. The reset codes match the table rows for
  585 Hz (gyroscope) and 1163 Hz (accelerometer). Pages 27, 88, 89, 94.
- Gyroscope notch filter is on at reset, factory-trimmed (pages 88–90).
- Temperature filter at reset: 4000 Hz, 0.125 ms (page 78).

### Power use

Typical, 1.8 V, 25 °C (page 13): accelerometer + gyroscope low-noise **0.88 mA**;
accelerometer only 0.28 mA; gyroscope only 0.73 mA; sleep 7.5 µA. No maximum and
no 3.3 V figure. If the current is the same at 3.3 V (assumption), 0.88 mA is 2.9 mW.

## Proposed start-up list

Waits shown are datasheet minimums; the engine may wait longer. Ignore INT1
until step 17 is done. "Reset" is the value before the write.

1. Wait at least 1 ms after power is good (page 14).
2. Write `76` = `00` (reset 00). Needed because the FPGA can restart while the
   IMU keeps power and sits in another bank. In bank 1, address `11` is
   factory-trim data (page 90), so step 3 would damage the setting.
3. Write `11` = `01` (reset 00): soft reset (page 63).
4. Wait at least 1 ms with no register access at all (page 63).
5. Write `76` = `00` (reset 00). Cheap safety (our choice).
6. Write `4C` = `33` (reset 30): I2C off. Do this before any magnetometer traffic.
7. Read `75`, expect `47`.
8. Read `2D`, expect `10`: reset done. This read clears it. Check bit 4 only.
9. Write `14` = `03` (reset 00): INT1 pulsed, push-pull, active high.
10. Write `64` = `00` (reset 10): required INT fix, 100 µs pulse.
11. Write `62` = `00` (reset 10): no FSYNC tag in the temperature low bit.
12. Write `4F` = `06` (reset 06): gyroscope ±2000 °/s, 1 kHz. Use `07` for 200 Hz.
13. Write `50` = `06` (reset 06): accelerometer ±16 g, 1 kHz. Use `07` for 200 Hz.
14. Write `65` = `08` (reset 10): data ready to INT1 only.
15. Write `4E` = `0F` (reset 00): both sensors on, low-noise.
16. Wait at least 200 µs with **no register writes** (page 75).
17. Wait for the sensors to settle: gyroscope drive ready 30 ms typical (page 11),
    accelerometer 10 ms typical (page 12), temperature 14 ms maximum (page 14).
    50 ms is a sensible total (our choice; the datasheet gives no gyroscope maximum).
18. Start reading on INT1 rising edges.

Once turned on, keep the gyroscope on for at least 45 ms before turning it off (page 75).

### INT1 behaviour

- At reset INT1 is **open-drain and active low** (page 64). It needs a pull-up
  until step 9 changes it, so its level before then means nothing.
- Pulsed mode: nothing has to be read to release the pin. The pulse is 100 µs
  (`64` bit 6 = 0) or 8 µs (bit 6 = 1). Page 84. Table 4 gives 8–100 µs (page 14).
- With `64` bit 5 = 0 the pin also stays inactive for at least 100 µs. Below
  4 kHz both settings are allowed. At 4 kHz and above bits 6 and 5 must both be 1:
  write `60` (page 84).
- Latched mode (`14` bit 2 = 1, not proposed): `63` bits 5:4 choose the clear:
  00 or 01 = read `2D`; 10 = read a sample register; 11 = both (page 83).

## Sample read

- Bank 0, first address **`1D`**, **14 bytes**, last address `2A`. First byte on the
  bus is `9D` (`1D` with the read bit set).
- Length at 1 MHz: 15 bytes = 120 µs plus chip select time.
- 16 bits each, two's complement, **high byte first** at reset (`4C` bit 4 = 1).
  Pages 11, 12, 14, 74.

| Byte | Address | Content | Page |
|---|---|---|---|
| 0, 1 | 1D, 1E | Temperature high, low | 64, 65 |
| 2, 3 | 1F, 20 | Accelerometer X high, low | 65 |
| 4, 5 | 21, 22 | Accelerometer Y high, low | 65, 66 |
| 6, 7 | 23, 24 | Accelerometer Z high, low | 66 |
| 8, 9 | 25, 26 | Gyroscope X high, low | 66 |
| 10, 11 | 27, 28 | Gyroscope Y high, low | 67 |
| 12, 13 | 29, 2A | Gyroscope Z high, low | 67 |

- **One sample set?** Not stated. The registers are typed "SYNCR", which the
  datasheet never explains, and page 23 only says they may be read at any time.
  Finishing the burst before the next sample avoids the question: 120 µs against
  1 ms at 1 kHz. 4 kHz (250 µs) still fits; 8 kHz (125 µs) does not at 1 MHz.
- Before the first sample every value reads −32768 (`8000`). At the reset setting
  real samples never go below −32766, so −32768 always means "no data". Pages 58, 59, 73.
- Temperature in °C = value / 132.48 + 25 (pages 24, 65). Offset at 25 °C up to ±5 °C (page 14).

| Gyroscope range | Counts per °/s (page 11) | | Accelerometer range | Counts per g (page 12) |
|---|---|---|---|---|
| ±2000 | 16.4 | | ±16 g | 2048 |
| ±1000 | 32.8 | | ±8 g | 4096 |
| ±500 | 65.5 | | ±4 g | 8192 |
| ±250 | 131 | | ±2 g | 16384 |
| ±125 | 262 | | | |
| ±62.5 | 524.3 | | | |
| ±31.25 | 1048.6 | | | |
| ±15.625 | 2097.2 | | | |

**Timestamp without the FIFO?** No general per-sample one. Two partial features:

- Bank 1 `62`–`64` hold a 20-bit counter, but only as latched by a write to `4B`
  bit 2, and only if `54` bit 4 is set (pages 72, 80, 91, 92). That is the time of the write, not of the sample.
- Bank 0 `2B`–`2C` hold the time from an FSYNC edge to the latest sample (pages 67, 68). FSYNC mode only.

The FPGA tick at the INT1 edge is simpler and already in our time base.

## Pin 9

- Function at reset: **INT2** (`7B` = 00, page 93), an open-drain output (page 64)
  with no interrupt routed to it (`68` and `69` reset to 00, pages 85, 86). So it
  should not drive (our reasoning), and an FPGA output on the net is safe.
- **Unused: drive low.** The datasheet asks for ground when FSYNC is not used
  (page 19). It gives no rule for unused INT2. Do not leave it floating.
- **Never set `14` bit 4 (INT2 push-pull) or route anything to INT2** while the
  FPGA drives the pin: two outputs would fight.

### External clock option

Range 31–50 kHz, 32 kHz typical (page 14). **Duty cycle, jitter and edge rate are
not specified.** 96 MHz / 3000 = 32 kHz exactly; use 1500 ticks high and 1500 low.

Insert between steps 13 and 14 of the start-up list, while the sensors are off:

1. Start the 32 kHz output on `imu_sync`.
2. Write `76` = `01` (reset 00): bank 1.
3. Write `7B` = `04` (reset 00): pin 9 becomes the clock input (page 93).
4. Write `76` = `00`: back to bank 0.
5. Write `4D` = `95` (reset 91): external clock required (page 74).

The datasheet gives no order for these steps; this order is our choice. It also
does not say what happens if the clock stops, so keep it running until the next reset.

What it changes:

- Data rates scale by (clock / 32 kHz). At exactly 32 kHz the table rates are
  true, e.g. 1 kHz = 96 000 FPGA ticks per sample (page 57; tick count is ours).
- Without it the rate follows the internal clock: ±1 % at 25 °C with the
  gyroscope on, ±2 % over temperature (page 14). Page 23 quotes ±1 % with the
  gyroscope clock and ±8 % with the RC oscillator, while page 14 says ±3 % for the latter.
- Better gyroscope scale accuracy, and samples locked to the FPGA clock (page 23).
- FIFO timestamps need a factor 32.768/30 instead of 32/30 (page 58). We do not use them.

## Compared with DESIGN.md

DESIGN gives almost no IMU numbers; it says they live in `sens_script.svh`,
which does not exist yet. Changes needed first:

- 5.6 "set-up list of register writes": DESIGN says writes only; datasheet needs **waits**
  (1 ms after reset, page 63; 200 µs after power-on of the sensors, page 75) and
  **reads** (identity, page 87). **Change:** list entries must be write, wait or read-and-check.
- 5.6 "Both chips share the clock and data-out pins": wiring is allowed (page 52), but
  the IMU's I2C is on those pins (page 19). **Change:** IMU `4C` = `33` must come before
  any magnetometer access, even if only the magnetometer is enabled (`imu_en` = 0).
- 5.6 pass-through "any sensor register": DESIGN has no bank idea; datasheet has banks
  (page 87). **Change:** say that a pass-through write to `76` moves the sample burst to the wrong
  bank. Either stop sampling first, or have the engine write `76` = `00` afterwards.
- 5.6 `pt_reg[7:0]`: DESIGN says 8 bits; the address is 7 bits (page 52). **Change:** say bit 7 is
  ignored and the engine sets it from `pt_read`.
- 5.6 `imu_int1`: DESIGN gives no polarity or drive; datasheet says open-drain, active low at
  reset (page 64). **Change:** state that set-up makes it push-pull, active high, 100 µs pulse,
  that the rising edge is used, and that it is ignored until `init_done`.
- 11 "IMU and magnetometer register addresses, memory": **Change** the IMU half to
  "checked, see `docs/rev1/datasheets/imu.md`".

Confirmed or optional:

- 5.6 `SCLK_DIV` = 48, 1 MHz: DESIGN says 1 MHz; datasheet says up to 24 MHz (page 16). No change.
- 5.6 "A reading is one burst": datasheet allows it, `1D`, 14 bytes (pages 52, 60). No change.
- 5.6, 6 and 11 FSYNC pin low when unused: DESIGN says driven low; datasheet says connect to ground if
  FSYNC is unused (page 19). Correct. **Change** section 11 to "checked". At reset the pin is INT2, not FSYNC (page 93).
- 5.6 `imu_id`: DESIGN names no value; datasheet says `47` at address `75` (page 87). Add it.
- 5.6 `imu_sync_o`: could also carry 32 kHz (page 14). Optional addition.
- 3 SENSOR payload "in bus order": works, but the IMU sends **high byte first** (page 74) while the rest
  of the record is little-endian. **Change:** say so. (`4C` = `23` would make the IMU little-endian; not proposed.)
- 3 `t_cap` is the data-ready edge: fits. Add a note about the filter delay, 2.1 ms at 1 kHz (page 32).

## Not found or unclear

- Minimum chip select high time: not given. At 1 MHz, one half-period (500 ns) is a reasonable choice, not a datasheet value.
- SPI address auto-increment: implied, never stated for SPI.
- Whether the sample registers are frozen during a burst: not stated.
- When INT1 rises relative to the sample registers being updated: not stated.
- Gyroscope start-up maximum, and what the gyroscope registers show before it is ready: not stated.
- Whether a soft reset restores every register, and whether the 45 ms minimum gyroscope on-time applies before one: not stated.
- External clock: duty cycle, jitter, enabling order and loss-of-clock behaviour not stated.
- `4C` bits 1:0 read 00 at reset, a code the same table calls reserved. 11 is the only listed code that keeps SPI on.
- Whether turning I2C off also blocks I3C: not stated.
- Bits 7:2 of `7A` are printed as reserved although bit 6 is defined (page 92): a printing error.
- Supply current at 3.3 V, and any maximum: not given.
- Internal pull resistors on any pin: none mentioned. `imu_miso` floats when `imu_cs_n` is high, and INT1 floats until step 9, unless the board or FPGA pulls them.
- **Later revisions.** This is revision 1.2 of a pre-production sheet; no later one was compared.
  Before layout or RTL freeze, check in the current revision: SPI timing, power-up and reset waits,
  `INT_CONFIG1` bit 4, reset values of `4C`, `4D` and `62`, external clock limits and duty cycle, supply current, and the SPI settings on page 57.
