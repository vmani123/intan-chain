# ESP32-C5 module facts for the FPGA design

Page marks: **M** = module datasheet, **C** = chip datasheet (printed page = PDF page).
Lines marked *(inference)* are conclusions drawn from the facts, not statements in a datasheet.

## Documents

| Document | Version | Date | Pages |
|---|---|---|---|
| ESP32-C5-WROOM-1 & WROOM-1U Datasheet | 1.3 | 2026-09-03 (M61) | 62 |
| ESP32-C5 Series Datasheet | 1.5 | 2026-09-03 (C95) | 96 |

The module is the N8R8 variant: 8 MB quad flash, 8 MB quad PSRAM, chip ESP32-C5HR8 (M4).
That chip is listed as revision v1.0 or v1.2 (C14).
The module datasheet calls its electrical values preliminary (M32), although v1.0 and later are "official" releases (M58).

## Pin table check

All 22 listed module pins carry the listed pin name. **No mismatches** (M13, M14).
The net names were also checked against the small image of the schematic page.

Reset state is from C19–C20, and the special functions are from M13–M14.
"At reset" and "after reset" are the datasheet's two columns.
"Input" = input enabled. "None" = the cell is blank: no input enable, output enable or pull listed.
Only TX0 is ever listed with its output enabled.

| Board net | Module pin | GPIO | Special functions | At reset | After reset | Page |
|---|---|---|---|---|---|---|
| MCU_EN | 3 | EN (CHIP_PU) | high = on, low = chip off; must not float | – | – | M13, C29 |
| FPGA_QSPI_D1 | 4 | 2 | **strap**, JTAG MTMS, FSPIQ, ADC, LP UART/I2C | input, no pull | input, no pull | M13, C19 |
| MCU_IO3_STRAP | 5 | 3 | **strap**, JTAG MTDI, ADC, LP UART/I2C | input, no pull | input, no pull | M14, C19 |
| MCU_IO0 | 6 | 0 | 32 kHz crystal P, LP UART | none | none | M14, C19 |
| VBATT_ADC | 7 | 1 | 32 kHz crystal N, ADC1_CH0, LP UART | none | none | M14, C19 |
| FPGA_QSPI_CLK | 8 | 6 | FSPICLK, ADC | input, no pull | input, no pull | M14, C19 |
| SDIO_D1 | 9 | 7 | **strap**, FSPID, SDIO_DATA1 | input, no pull | input, no pull | M14, C19 |
| FPGA_QSPI_D0_SDIO_D0 | 10 | 8 | SDIO_DATA0, comparator | none | input, no pull | M14, C19 |
| ESP_READY_SDIO_CLK | 11 | 9 | SDIO_CLK, comparator | none | input, no pull | M14, C19 |
| FPGA_QSPI_CS_SDIO_CMD | 12 | 10 | FSPICS0, SDIO_CMD | none | input, no pull | M14, C19 |
| SDIO_D3 | 13 | 13 | USB D-, SDIO_DATA3 | none | input, no pull (USB function on) | M14, C20 |
| SDIO_D2 | 14 | 14 | USB D+, SDIO_DATA2 | **USB pull-up** | input, **USB pull-up** | M14, C20 |
| MCU_BOOT | 15 | 28 | **strap** (boot mode) | input, pull-up | input, pull-up | M14, C20 |
| FPGA_QSPI_D2 | 16 | 5 | JTAG MTDO (an output function), FSPIWP, ADC, LP UART | input, no pull | input, no pull | M14, C19 |
| FPGA_QSPI_D3 | 17 | 4 | JTAG MTCK, FSPIHD, ADC, LP UART | none | input, **pull-up** | M14, C19 |
| not connected | 18 | 27 | **strap** (boot mode, ROM messages) | input, pull-up | input, pull-up | M14, C20 |
| MCU_IO23 | 21 | 23 | – | none | input, no pull | M14, C20 |
| MCU_LED | 23 | 24 | – | none | input, no pull | M14, C20 |
| MCU_UART_RX0 | 24 | 12 | U0RXD | none | input, pull-up | M14, C20 |
| MCU_UART_TX0 | 25 | 11 | U0TXD | none | input + **output on** (C20); pull-up only (C90) | M14 |
| MCU_IO25_STRAP | 26 | 25 | **strap** (SDIO edges) | input, no pull | input, no pull | M14, C20 |
| not connected | 27 | 26 | **strap** (boot mode) | input, no pull | input, no pull | M14, C20 |

Default functions after a normal boot, before firmware changes them (C23, C20):
IO2/3/4/5 = JTAG names; IO7/8/9/10 = SDIO slave; IO13/14 = USB; IO6 = plain GPIO.

**What the FPGA sees on `esp_ready` (IO9)**

| Phase | Module side | Level at the FPGA |
|---|---|---|
| EN low / in reset | nothing enabled | low, only because of the FPGA pull-down |
| Boot, before firmware sets the pin | input, no pull, no output | low, same reason |
| Light-sleep | all GPIOs high impedance (M35) | low, same reason |
| Firmware has set the pin | driven | as driven |

The module gives no defined level itself. The FPGA pull-down is therefore **required**; it is present in `hdemg_rev1_pins.xdc` line 96.
Module pin leakage is at most 50 nA (M32), so it does not disturb the pull-down.
Neither datasheet lists any power-up pulse or glitch on GPIO pins.

## Strapping pins

Sources: M16–M20, same text in C33–C37.

| Strap | Selects | Default pull | Board net and parts | Level on this board |
|---|---|---|---|---|
| GPIO28 | boot mode | weak pull-up = 1 | MCU_BOOT, button to GND, no external pull-up | 1; 0 while the button is held |
| GPIO27 | boot mode; ROM message printing (only with changed eFuses) | weak pull-up = 1 | not connected | 1 |
| GPIO26 | boot mode | floating | not connected | undefined, harmless here (see below) |
| GPIO25 | SDIO clock edges | floating | MCU_IO25_STRAP, R29 10 k up fitted, R32 not fitted | 1 |
| GPIO3 (MTDI) | SDIO clock edges | floating | MCU_IO3_STRAP, R31 10 k down fitted, R28 not fitted | 0 |
| GPIO7 | JTAG source, **only if** eFuse JTAG_SEL_ENABLE is burnt | floating; must not be left floating (M19) | SDIO_D1, 10 k pull-up, FPGA `sdio_d[1]` | 1 |
| GPIO2 (MTMS) | **not stated** (listed as a strap, no function given) | floating | FPGA_QSPI_D1, no resistor, FPGA `qspi_dq[1]` | whatever the FPGA drives |

Boot modes (M18):

| GPIO26 | GPIO27 | GPIO28 | Mode |
|---|---|---|---|
| any | any | 1 | normal boot from flash |
| any | 1 | 0 | download mode 0 (UART, USB; SPI slave on chip revision v0.1 only) |
| 0 | 0 | 0 | download mode 1 (UART, SDIO) |

- GPIO26 floating does not matter: GPIO28 = 1 ignores it, and with the button held GPIO27 = 1 also ignores it.
- SDIO edges on this board (GPIO25 = 1, GPIO3 = 0): sample on rising, drive on falling. This concerns SDIO only, not the SPI link.

Timing:

| Item | Minimum | Page |
|---|---|---|
| Strap setup before EN goes high | 0 ms | M17 |
| Strap hold after EN is high | 3 ms | M17 |
| Supply stable before EN goes high | 50 µs | M20 |
| EN low time for a reset | 50 µs | M20 |

EN counts as high at 0.75 × VDD and low at 0.25 × VDD (M33).
With 10 k and 1 µF, EN reaches 0.75 × VDD about 14 ms after it is released *(calculated)*.
Straps are latched at Chip Reset and kept until power-down or shutdown; afterwards the pins are ordinary IO (M17).

**Consequences for the FPGA**

- FPGA-driven lines on strapping pins: **one**, `qspi_dq[1]` on GPIO2.
- FPGA-connected but input-only strapping pin: `sdio_d[1]` on GPIO7.
- `qspi_sclk`, `qspi_cs_n`, `qspi_dq[0]`, `qspi_dq[2]`, `qspi_dq[3]`, `esp_ready`, `sdio_d[2]` and `sdio_d[3]` are not on strapping pins.
- The three boot-mode pins (GPIO26, 27, 28) do not reach the FPGA. By the published boot table, **continuous FPGA driving cannot stop a flash boot or force a download mode.**
- No forbidden level for GPIO2 is published, and none can be ruled out, because its function is not given.
- Never drive `sdio_d[1]` low during a module reset. With default eFuses the level has no effect; with JTAG_SEL_ENABLE burnt, 0 moves JTAG onto the QSPI data pins.
- With default eFuses JTAG comes from the USB block, not from IO2–IO5 (M20). FPGA traffic on those pins therefore does not reach JTAG *(inference)*. If eFuses ever select pad JTAG, IO5 (MTDO) becomes an output and would fight `qspi_dq[2]`.

## Fast SPI pins

Dedicated pins from C23 and C28. Signal directions from C22.

| SPI2 signal | Dedicated GPIO | Board line on that GPIO | Board line wanted | On the dedicated pin? |
|---|---|---|---|---|
| FSPICLK | 6 | FPGA_QSPI_CLK | clock | yes |
| FSPICS0 | 10 | FPGA_QSPI_CS_SDIO_CMD | chip select | yes |
| FSPID (D, IO0) | **7** | SDIO_D1 | data 0 | **no, data 0 is on GPIO8** |
| FSPIQ (Q, IO1) | 2 | FPGA_QSPI_D1 | data 1 | yes |
| FSPIWP (WP, IO2) | 5 | FPGA_QSPI_D2 | data 2 | yes |
| FSPIHD (HD, IO3) | 4 | FPGA_QSPI_D3 | data 3 | yes |

- GPIO8 has no SPI2 function in the dedicated multiplexer. Data 0 **must** use the routing matrix.
- SPI2 signals may go to any GPIO through the matrix (C28 note 2), so the board wiring is usable.
- SPI2 slave mode: 40 MHz clock at most; all four SPI modes; 1/2/4-line half duplex supported (C56, M22).
- Matrix penalty: the datasheet only says it may affect signal latency (C22). No number and no lower clock limit are given.
- No setup, hold or clock-to-output times are given for SPI slave mode.
- Option without a board change *(inference)*: the FPGA could send data 0 on `sdio_d[1]` (GPIO7), and firmware could use GPIO8 for the return UART. All six SPI signals would then be on dedicated pins. It is not needed on datasheet grounds at 8 MHz.

## SDIO slave pins

From C23 and C28. **All six match the net names.**

| Signal | GPIO | Net |
|---|---|---|
| CLK | 9 | ESP_READY_SDIO_CLK |
| CMD | 10 | FPGA_QSPI_CS_SDIO_CMD |
| DATA0 | 8 | FPGA_QSPI_D0_SDIO_D0 |
| DATA1 | 7 | SDIO_D1 |
| DATA2 | 14 | SDIO_D2 |
| DATA3 | 13 | SDIO_D3 |

- SDIO clock range 0–50 MHz (C62). Not supported by chip revisions v0.0 and v0.1 (C63).
- Four-line SDIO cannot be used together with USB Serial/JTAG, because of DATA2/DATA3 (C26).
- These are the default functions of IO7–IO10 after boot. `esp_ready` is then the SDIO clock input, so the FPGA must never drive or toggle it.

## Spare lines (IO7, IO13, IO14)

- UART0 and UART1 signals can go to any GPIO through the matrix (C28 note 2). **A UART transmit on IO7 is allowed**; it is also allowed on IO13 and IO14.
- None of the three is used by the flash or PSRAM. In this variant only module pin 19 (GPIO15) is taken by the PSRAM (M14, M15 note 3), and it is unconnected on the board.

| Line | FPGA pin | Default level before firmware | Notes |
|---|---|---|---|
| IO7 | `sdio_d[1]` | high (10 k board pull-up) | Same as UART idle, so no false start bit. JTAG strap: keep the pull-up. |
| IO14 | `sdio_d[2]` | **high** (10 k board pull-up plus module USB pull-up) | USB D+ by default. Firmware must turn off the USB function to use it as GPIO (C21, C26). |
| IO13 | `sdio_d[3]` | high (10 k board pull-up) | USB D- by default, same firmware step. |

- **"High = wireless up" on IO14 reads as "up" while the module is in reset, booting, or running firmware that never sets the pin.**
- IO13 and IO14 default drive strength is 40 mA; all other pins 20 mA (C20 note 3).
- ROM messages also go to the USB block by default (M19). The datasheets do not say whether IO13/IO14 move when no USB host is present. Ignore both lines until firmware is running.

## Logic levels

From M32–M33 (same values C71), at 3.3 V and 25 °C. Volts in the last column are calculated for VDD = 3.3 V.

| Item | Limit | At 3.3 V |
|---|---|---|
| Input high | min 0.75 × VDD, max VDD + 0.3 V | 2.475 V to 3.6 V |
| Input low | min -0.3 V, max 0.25 × VDD | -0.3 V to 0.825 V |
| Output high (high-impedance load) | min 0.8 × VDD | 2.64 V |
| Output low (high-impedance load) | max 0.1 × VDD | 0.33 V |
| Input current, high or low | max 50 nA | – |
| Weak pull-up / pull-down | typ 45 kΩ each | – |
| Pin capacitance | typ 2 pF | – |
| Source / sink current at strongest setting | typ 40 mA / 28 mA | – |

- Default drive: 20 mA, except IO13/IO14 at 40 mA (C20).
- Module supply: 3.0 to 3.6 V; the source must deliver at least 0.6 A (M32).

Supply current (M33–M35):

| Mode | Current |
|---|---|
| Wi-Fi 2.4 GHz transmit, peak | 238–313 mA |
| Wi-Fi 5 GHz transmit, peak | 377–403 mA |
| Wi-Fi 2.4 GHz receive, peak | 87–91 mA |
| Wi-Fi 5 GHz receive, peak | 110–113 mA |
| Bluetooth LE transmit at 19 dBm / receive, peak | 319 / 79 mA |
| 802.15.4 transmit at 19 dBm / receive, peak | 321 / 78 mA |
| Modem-sleep, CPU 240 MHz, typical | 18–43 mA |
| Light-sleep, typical | 0.06–0.25 mA |
| Deep-sleep, typical | 0.012 mA |
| EN low, typical | 0.002 mA |

Transmit figures are at 100 % duty. No typical transmit or receive figures are given, only peaks.

## Rules for the FPGA

1. Keep the pull-down on `esp_ready`. Never drive that net.
2. Start a transfer only while the synchronized `esp_ready` is high.
3. Do not use `sdio_d[2]` high alone as "wireless up". Qualify it with `esp_ready` and a valid message from the module, or change the meaning to active low.
4. Keep `sdio_d[3:1]` as inputs with no FPGA pull-down. The 10 k pull-ups set the safe level.
5. Idle levels: `qspi_cs_n` high, `qspi_sclk` low, data lines static. `qspi_master.sv` already idles with data = 0. No idle line may toggle during a module boot.
6. Recommended, not demanded by the datasheets: tri-state `qspi_dq[3:0]` while `esp_ready` is low and no transfer is running. It removes the unknown on GPIO2 (strap with no stated function) and any fight with IO5 (MTDO). Enable the data outputs before `qspi_cs_n` falls.
   - Lines without a board pull are `qspi_dq[1]`, `[2]` and `[3]`. An FPGA pull-down suits `[1]` and `[2]`. On `[3]` it would work against the module's own pull-up.
   - Keep driving `qspi_cs_n` and `qspi_sclk`; the clock has no pull on either side.
7. Never drive a module pin above the module supply + 0.3 V (M32). FPGA outputs must therefore stay off, or low, until the module 3.3 V is up. This is automatic only if both use the same rail.
8. Keep SCLK at or below 40 MHz.
9. The FPGA cannot see EN. Treat a long low on `esp_ready` as a possible module reset. On its return, drop any partly received UART frame.

## Compared with DESIGN.md

- **5.4, bus protocol of `qspi_master.sv`:** the datasheets confirm four-line half-duplex slave mode. They do not give the command bytes, the 8 dummy clocks or the re-arm gap. The comments in that file cite the ESP32-S3, not the C5.
- **5.4, `qspi_div` = 6 (8 MHz):** well below the 40 MHz slave limit.
- **5.4, `link_en` low when the ESP says wireless is down:** with no firmware driving IO14, the line reads "up". So `link_en` alone does not protect; `esp_ready` must also gate sending.
- **5.7, spill when `esp_ready` is low or the link is reported down:** the `esp_ready` half works during a module reset (line goes low). The link-level half does not (line goes high).
- **6, `sdio_d[3:1]` never driven:** correct, keep it.
- **6, no statement about the QSPI outputs while the module resets:** add rules 5 and 6.
- **8, UART on `sdio_d[1]`, idle high:** allowed on IO7, and the pull-up gives the right idle level during reset.
- **8, `sdio_d[2]` high = wireless up:** wrong default level; see rule 3. Firmware must also release IO14 from USB and set it before raising `esp_ready`.
- **8, `sdio_d[3]` spare:** IO13, USB D- by default, pulled high.
- **8 and 11, "ESP pins behind `sdio_d[3:1]` unknown":** now known: IO7, IO14, IO13 for bits 1, 2, 3. Only IO7 is a strapping pin, and the FPGA only listens on it.

## Not found or unclear

- **GPIO2 (MTMS) strap function.** It is in the strapping-pin tables (M16, C33) and the restricted list (C27), but no table says what it selects. The Technical Reference Manual, the hardware design guidelines or the errata may say.
- **Which resets re-sample the straps.** The text says "Chip Reset" and refers to the Technical Reference Manual.
- **TX0 after reset.** C20 says input and output enabled; C90 says pull-up only. TX0 does carry ROM boot messages by default (M19) and has 499 Ω in series inside the module (M47). It does not go to the FPGA.
- **Footnote 5 on C20–C21** (pull-up depends on the pad-JTAG eFuse) is attached to GPIO28. Its content seems to fit MTCK (GPIO4) better. The default is a pull-up on both pins either way.
- **Level of pins with blank reset cells.** Blank is read here as "nothing enabled"; the datasheet does not define it.
- **Power-up glitches on GPIOs:** not mentioned. This is not proof that there are none.
- **Absolute maximum for signal pins:** only supply limits are listed (M32, C70). The VDD + 0.3 V figure comes from the input-high row.
- **Driving pins while EN is low or the module is unpowered:** no explicit rule, and no injection-current limit.
- **SPI slave timing, and the matrix delay in ns:** not given.
- **Boot time until firmware runs:** not given.
- **ROM activity on the board's SPI pins:** none described for a flash boot. The flash uses separate pins that do not leave the module (C32, M47).
- **USB pull-up value on IO14:** not given.
- **Supply dips:** the chip resets itself on a supply glitch, threshold about 2.7 V by default (C54). A module reset can therefore happen without the button.
- **Not checked here:** the FPGA's own output levels, pull-down value and pin state before configuration (they are in the AMD documents), and whether the FPGA bank and the module share one 3.3 V rail.
