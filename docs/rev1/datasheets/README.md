# Datasheets behind the Rev1 FPGA code

The project owner asked for every relevant datasheet to be found and read
before any code was written. This folder holds what was taken from each one:
values, sequences and page numbers, written in our own words. **The PDFs are
not in the repository** (they are the manufacturers' documents); the table says
where each came from so either session can fetch its own copy. The owner has
approved downloading datasheets from manufacturer and distributor sites.

**The Mac session owns this folder.** `DESIGN.md` is still the contract: when a
fact sheet and `DESIGN.md` disagree, say so in your status file.

| Part on the board | Document, revision | Fact sheet | Fetched from |
|---|---|---|---|
| PSRAM IS66WVS16M8FBLL-104NLI (IC3, IC13) | ISSI IS66/67WVS16M8FALL/BLL, Rev. A, 01/16/2025, 34 pages | `psram.md` | SparkFun's copy of the ISSI datasheet (`cdn.sparkfun.com/assets/a/7/e/0/0/IS66WVS16M8FBLL-104NLI-COM-29556.pdf`) |
| PSRAM APS6404L-3SQR (possible substitute, not on the schematic) | AP Memory, Rev. 2.3, 24 pages | `psram.md` | `pjrc.com/store/APS6404L_3SQR.pdf` |
| Motion sensor ICM-42688-P (IC6) | TDK DS-000347, **Revision 1.2 (2020)**, 109 pages | `imu.md` | a third-party mirror; the manufacturer's site refused an automated fetch |
| Magnetometer MMC5983MA (IC5) | MEMSIC, Rev A, 4/3/2019, 20 pages | `mag.md` | DigiKey's copy (`mm.digikey.com/.../MMC5983MA_RevA_4-3-19.pdf`) |
| Radio module ESP32-C5-WROOM-1 (IC2) | Espressif module datasheet v1.3 (62 pages) and chip datasheet v1.5 (96 pages) | `esp32c5.md` | `documentation.espressif.com` |
| Headstage chip RHD2164 | Intan RHD2164 datasheet, 17 pages | `rhd2164.md` | `intantech.com/files/Intan_RHD2164_datasheet.pdf` |
| Real-time clock PCF8563 (U2) | NXP, 50 pages | none needed: it is on the ESP's I²C pins only | `nxp.com/docs/en/data-sheet/PCF8563.pdf` |

## Not fetched, and what that leaves open

| Document | Why not | What depends on it |
|---|---|---|
| ICM-42688-P datasheet, current revision (1.8, 2023) | The manufacturer's site answers automated fetches with an error. The 2020 revision was used | Register values in `imu.md` should be compared with the current revision before the board is powered. One click in a browser gets it |
| RHD2000 series datasheet | Not looked for yet; the RHD2164 datasheet defers to it for some values | Listed in `rhd2164.md` |
| SD Physical Layer Simplified Specification | The download asks the reader to accept a licence, which is the owner's to accept | `sd_spi_writer` follows the published SPI-mode protocol; nothing was copied from the document |
| TF-01A socket datasheet | Not found on a site that allows a plain fetch | Which way the card-detect switch works; kept as a register bit |
| CP2105 datasheet | The manufacturer's site refused an automated fetch | Only the baud-rate range of the bridge's standard port; 115200 is known to work |
| Spartan-7 data sheet DS189 | The manufacturer's site did not return the PDF to a plain fetch | Nothing in the code; Vivado carries the timing and power data |
| SiT8008 oscillator, S25FL128L flash | Not needed for the code | — |
