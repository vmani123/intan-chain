# Rev1 board facts the FPGA code depends on

Read by the Mac session from the schematic PDF exported on **2026-12-26**
(seven sheets: Main, FPGA, Wireless, Flash, IMU, Power, Interface). Each item
was read from the page image, and the pin numbers were cross-checked against
the PDF's embedded net text. Nothing here has been checked in Altium yet: that
is desktop work package DA in `PLAN.md`. **The Mac session owns this file.**

The netlist table in the repository (`fpga/boards/hdemg_rev1_netlist_pins.csv`)
is from the earlier export of 21–22 December and does not have the new pin.

## What changed since the 22 December schematic

Found by comparing the text of the two PDFs sheet by sheet.

| Change | Effect on the FPGA code |
|---|---|
| A second PSRAM, IC13, same part as IC3 (IS66WVS16M8FBLL-104NLI). It shares `BUF_CLK` and `BUF_IO0`–`3` with IC3 and has its own chip select, new net **`BUF_CS2` on FPGA ball J15** | The buffer is now 32 MB on two chips. New port `buf_cs_n[1]`; `buf_cs_n` became a 2-bit vector. Driver and ring change: `DESIGN.md` 4.4, 5.2, 5.3 |
| FPGA ordering code is now XC7S50-2CSGA324**I** (was `C`) | Same package, same speed grade, industrial temperature range. The Vivado part stays `xc7s50csga324-2`. Use the industrial range for the worst-case power figure |
| Oscillator Y1 is now SiT8008AC-11-33E-100.000000 (was ASDMB-100.000MHZ) | None: still 100 MHz into ball F14 through 33 Ω. Its enable pin is tied to 3.3 V |
| 2.5 V regulator is now AP2112K-2.5 (was TLV75525) | None |
| Sheet port `FLASH_BUFFER` renamed `PSRAM_BUFFER` | None |

Pins on sheets 3, 5, 6 and 7 did not change (only the date did).

## ESP32-C5 module (IC2, ESP32-C5-WROOM-1-N8R8)

| Board net | FPGA port | Module pin | ESP GPIO | On the net |
|---|---|---|---|---|
| `FPGA_QSPI_CLK` | `qspi_sclk` | 8 | IO6 | — |
| `FPGA_QSPI_CS_SDIO_CMD` | `qspi_cs_n` | 12 | IO10 | 10 k pull-up |
| `FPGA_QSPI_D0_SDIO_D0` | `qspi_dq[0]` | 10 | IO8 | 10 k pull-up |
| `FPGA_QSPI_D1` | `qspi_dq[1]` | 4 | IO2 | — |
| `FPGA_QSPI_D2` | `qspi_dq[2]` | 16 | IO5 | — |
| `FPGA_QSPI_D3` | `qspi_dq[3]` | 17 | IO4 | — |
| `ESP_READY_SDIO_CLK` | `esp_ready` | 11 | IO9 | no resistor; the FPGA's internal pull-down stays |
| `SDIO_D1` | `sdio_d[1]` | 9 | IO7 | 10 k pull-up |
| `SDIO_D2` | `sdio_d[2]` | 14 | IO14 | 10 k pull-up |
| `SDIO_D3` | `sdio_d[3]` | 13 | IO13 | 10 k pull-up |

Five 10 k pull-ups (R23, R25, R26, R27, R30) sit on the SDIO command and data
lines; which resistor is on which line should be confirmed in Altium, but there
are five resistors and five such lines.

Not connected to the FPGA: the module's EN (button, 10 k pull-up, 1 µF), IO28
(boot button), IO3 and IO25 (strap resistor pads, one of each pair not fitted),
IO1 (battery divider), IO24 (LED), and the UART to the USB bridge.

**Real-time clock.** The PCF8563 (U2, 32.768 kHz crystal, battery-backed) is on
the ESP's I²C pins only (IO0 clock, IO23 data). Its interrupt and clock outputs
are not connected. The FPGA can learn the time of day only from the ESP.

## PSRAM (IC3 and IC13)

| Chip pin | Net | FPGA ball |
|---|---|---|
| 1 CE# | `BUF_CS` (IC3), `BUF_CS2` (IC13); 10 k pull-up each | E14, J15 |
| 6 CLK | `BUF_CLK` | E15 |
| 5 SI/SIO0 | `BUF_IO0` | F15 |
| 2 SO/SIO1 | `BUF_IO1` | G13 |
| 3 SIO2 | `BUF_IO2`; 10 k pull-up at each chip | H13 |
| 7 SIO3 | `BUF_IO3`; 10 k pull-up at each chip | H14 |

Supply 3.3 V. With nothing driving, CE#, SIO2 and SIO3 read high.

## microSD socket (J24, TF-01A)

| Socket pin | Net | FPGA port | Pull-up |
|---|---|---|---|
| 1 DAT2 | `SD_DAT2` | `sd_dat[2]` | 10 k |
| 2 DAT3 / CD | `SD_DAT3` | `sd_dat[3]` | 10 k |
| 3 CMD | `SD_CMD` | `sd_cmd` | 10 k |
| 5 CLK | `SD_CLK` | `sd_clk` | — |
| 7 DAT0 | `SD_DAT0` | `sd_dat[0]` | 10 k |
| 8 DAT1 | `SD_DAT1` | `sd_dat[1]` | 10 k |
| CD1 (switch) | `SD_CD` | `sd_cd_n` | 10 k |

Every card line has its pull-up, so the earlier open question is closed. The
schematic does not show which way the card-detect switch works. The code
assumes it closes to ground when a card is in (`sd_cd_n` low = card present)
and keeps the polarity in a register bit until the socket's datasheet or the
board says otherwise.

## Motion sensor (IC6, ICM-42688-P) and magnetometer (IC5, MMC5983MA)

| Chip pin | Net | FPGA port |
|---|---|---|
| IMU 12 AP_CS | `IMU_CS` | `imu_cs_n` |
| IMU 13 AP_SCLK | `SENS_SCLK` (shared) | `sens_sclk` |
| IMU 14 AP_SDI | `SENS_MOSI` (shared) | `sens_mosi` |
| IMU 1 AP_SDO | `IMU_MISO` | `imu_miso` |
| IMU 4 INT1 | `IMU_INT1` | `imu_int1` |
| IMU 9 INT2 / FSYNC / CLKIN | `IMU_SYNC` | `imu_sync` |
| Mag 4 SPI_CS | `MAG_CS` | `mag_cs_n` |
| Mag 1 SCL / SPI_SCK | `SENS_SCLK` (shared) | `sens_sclk` |
| Mag 16 SDA / SPI_SDI | `SENS_MOSI` (shared) | `sens_mosi` |
| Mag 5 SPI_SDO | `MAG_MISO` | `mag_miso` |
| Mag 15 INT | `MAG_INT` | `mag_int` |

Both run from 3.3 V. The clock and data-in lines are shared; each chip has its
own chip select and its own data-out line. The magnetometer's shared pins are
also its I²C pins.

## USB-UART bridge (U1, CP2105)

The FPGA's UART is on the bridge's **standard** port (`FPGA_UART_TX` to the
bridge's RXD, `FPGA_UART_RX` from its TXD, CTS tied low). The ESP has the
enhanced port, with the two lines that reset it into its bootloader. 115200
baud is within the standard port's range.

## Port-select switch (SW6, four positions)

Sheet 7, "AFE Connector Select". One side of every position goes to 3.3 V.
The other side is the `CONN_SEL_A` to `CONN_SEL_D` line, each with its own
10 k resistor to ground (R64 to R67). So a closed switch reads high, an open
one reads low, and no line floats: the FPGA needs no pull on `conn_sel`.

## Lamps and buttons

| Net | FPGA port | Label on the schematic |
|---|---|---|
| `FPGA_LED0` | `led[0]` | Receiver Running |
| `FPGA_LED1` | `led[1]` | FPGA Heartbeat |
| `FPGA_LED2` | `led[2]` | QSPI Active |
| (DONE pin) | — | Bitstream Loaded |

All three are lit by a high level. `RST_BTN` is active high with a 10 k
pull-down. A separate button pulls the FPGA's PROGRAM_B low (reconfigure).

## Still to confirm in Altium (desktop package DA)

1. `BUF_CS2` is on ball J15 (pin function `IO_L23N_T3_15`), and no other FPGA
   pin moved since the 21 December netlist export.
2. The ESP GPIO behind each FPGA line, as in the table above.
3. Which five lines carry R23, R25, R26, R27 and R30.
4. Which way the TF-01A card-detect switch works.
5. Whether `ESP_READY_SDIO_CLK` has any resistor on the board.
