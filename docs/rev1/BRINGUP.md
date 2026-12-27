# First board: in which order to switch things on

For whoever has the first Rev1 board on the bench. Each step uses only what the steps
before it have proven, so a failure points at one thing. **The desktop session owns
this file.** Written before any board existed: where it says what you will see, that
is what the design does in simulation.

You need a USB cable, a serial terminal at 115,200 baud on the FPGA's port (the
bridge's *standard* port, not the ESP's), and a multimeter. Lines are sent as shown,
in upper case, and end with Enter. All numbers are hexadecimal. `R 1f` reads register
`1f`, `W 40 00000001` writes register `40`. A write answers `ok`; `err` means refused.
The full list is `REGISTERS.md`, and `CONTRACTS.md` section 4 for addresses below `40`.

**Take a note of every value you read**, also the good ones.

## 1. The FPGA is alive

Load `hdemg_rev1_emu.bit` first. It is the normal design plus two emulated headstage
chips inside the FPGA. Loading over USB is lost at power-off.

| Do | See | If not |
|---|---|---|
| look | the "Bitstream Loaded" lamp on, the heartbeat lamp blinking | no heartbeat: the 100 MHz oscillator or its supply |
| `R 1f` | `1f=1c100003` | other text: the wrong port. Another number: the wrong bitstream |
| measure the FPGA's supply currents, if the board lets you | below the worst-case column of `reports/power.md` (FPGA only) | far above: stop, look for a short |

## 2. The receiver works, with nothing plugged in

The emulated chips test everything inside the FPGA, so a later fault with a real
headstage is outside it.

| Do | See | If not |
|---|---|---|
| `W 03 00000008`, `W 01 0000bb80`, `W 00 00000003` | (emulator on, 2,000 samples a second, run) | |
| for each phase: `W 02 0000000p`, `W 00 00000003`, wait a second, `R 17`, `R 18` | both `00000000` for at least one phase `p` from 0 to f | no phase works: stop, this is a design or build fault |
| `R 19` at a good phase | `19=003a0035` | |

Now load the normal `hdemg_rev1.bit`. Everything below uses that one.

## 3. The buffer memory (PSRAM)

It starts by itself after reset.

| Do | See | If not |
|---|---|---|
| `R 49` | `49=000190fb`: both chips found, tested and in use, 32 MB | see below |
| `R 4a`, `R 4b` | `00xx5d9d` each, `xx` from `80` to `9f` | `xx5d0d` is the substitute part: half the size, works |

In `49`: bits 4 and 5 are "chip 0 / chip 1 answered", bits 8 and 9 "answered but failed
the line test", bits 6 and 7 "in use". An identity of `ffffff` or `000000` means the chip
does not answer at all: solder, supply or chip select. The line test failing with a good
identity points at one of the four data lines. The start-up runs only once, so press
reset after a repair. With one bad chip the board still works with 16 MB.

## 4. A real headstage

Set the port switch for the connector (`R 42`, last digit 0 to 3 = port A to D).

**Only the selected port is driven.** The FPGA lets go of the wires of the other three to
save current, so a headstage plugged in there sees open lines and may pick up nonsense as
commands. Best plug in only the one you use. After every change of the switch, start again
at step 1: the newly selected headstage may have lost its settings. If a port that is not
selected ever causes trouble, build with the top's parameter `AFE_OFF` = 0, which keeps
all four driven.

1. `W 03 00000000`, `W 04 00000003`, `W 01 0000bb80`, `W 00 00000003`.
2. **Find the phase.** For each `p` from 0 to f: `W 02 0000000p`, `W 00 00000003`, wait a
   second, `R 17`, `R 18`. Write down which phases give zero for both.
3. Take the middle of the good ones; with two, either. Then `R 19` and `R 1a` must read
   `003a0035`.
4. Do it again **for every cable length you will use**, and again after changing
   `SPI_DIV` (`W 04`). `reports/pads.md` says why.
5. Leave it running for ten minutes: `17` and `18` must stay zero.

If only the upper half of `17` or `18` has errors, only the chip's second data stream
(module B) fails. It has the narrower window: try the next phases. If nothing works at
any phase, `R 1b` says whether each data line moves at all, and
`docs/headstage-bringup.md` section 5 is a fault table for exactly this. That page is for
the older bench, so its tools may need a change before they accept this board.

## 5. The sensors

| Do | See | If not |
|---|---|---|
| `W 66 00000103`, wait 0.2 s, `R 6b` | `6b=07003047`: both identities right, set-up finished | a wrong identity byte is that chip or its data-out line; both wrong, the shared clock or data-in line |
| `R 6c`, wait 10 s, `R 6c` | about 10,000 more (`2710`) | |
| `R 6d`, wait 10 s, `R 6d` | about 1,000 more (`3e8`) | **note the real figure**: the datasheet contradicts itself here |
| `R 6e` | `00000000` | upper half counting: the interrupt line of a chip is not arriving, and the 50 ms watchdog does the work |

Then, only after that set-up, lay the board flat, `W 6a 01022300`, `R 6b`: the second
byte from the left is the top half of the up-down axis, about `08` or `f8` for one g.
Turn the board over: it must change to the other one.

## 6. The card

**Use an empty card. The recorder writes raw sectors from sector 2,048 on and destroys
any file system that is there.**

1. Find out how the detect switch works: `R 61` with the card in and with it out. The last
   bit must be 1 with the card in. If it is the other way round, use `W 5f 00000002`, and
   add 2 to every later write to `5f`.
2. `W 5f 00000101`, wait a second, `R 61`. Bits 0, 1 and 2 must be set (last digit 7).
   An old card of 2 GB or less ends in error `07` with last digit 1; it does not work here.
   An error code is in the second byte from the right; its table is in `REGISTERS.md`.
3. Record: `W 70 00000010`, `W 40 00000001`, `W 00 00000001`. After ten seconds stop with
   `W 40 00000000` **first**, then `W 00 00000000`.
4. `R 63` is the number of sectors written (512 bytes each), `R 7e` must read `00000001`:
   one session, no session ended in an error. `R 52` must be zero: nothing was lost.
5. `R 64` is the longest wait for the card, in clocks. Note it for each card model. The
   buffer covers it easily, but at half a second (`02dc6c00`) the recorder gives the
   card up with error `0b`, so a card that comes near is not a good one.

Leave the card's clock at 12 MHz. 24 MHz leaves no margin on this board
(`reports/pads.md`).

## 7. The ESP

With firmware on the module that takes the transfers. **Press reset first**: the link's
counters clear only there, and `59` also counts what is sampled while streaming is off.
Reset forgets the settings, so write the phase (`02`) and the rate (`01`) again, and
always switch streaming on (`40`) before sampling (`00`).

| Do | See | If not |
|---|---|---|
| `R 75` | bit 1 set: the ready line is high | the module is not up, or IO9 is not driven. The FPGA then sends nothing and releases the data lines, on purpose: one of them selects how the module boots |
| `W 40 00000001`, `W 00 00000001` | the transfer lamp flickers, `R 56` rises | |
| `R 59` | stays at 0 | live records are dropped: the ESP is too slow. They are sent again from the PSRAM, so look at `R 58` too |
| `R 14` | rises slowly or not at all | time spent waiting for the ready line, in clocks |

If the firmware also sends messages back (what it has received, the time of day), use
`W 40 00000003` instead: without bit 1 the FPGA does not listen to them.

Start at the default 8 MHz. Only then try a faster bus: `W 54 00000305` is 16 MHz.

## 8. The PSRAM at 48 MHz

Only needed above 8,100 raw samples a second. Every record read back from the PSRAM is
checked against its CRC, which makes the test easy, but reading back needs somewhere to
send to: the ESP of step 7.

1. Stop everything: `W 40 00000000`, `W 00 00000000`, `W 66 00000000`.
2. `W 48 00003031`: 48 MHz, phase 3. Start again as in step 7.
3. `R 4c`, wait ten seconds, `R 4c` again. Write the first value to `73`, the second to
   `74`, then `W 70 00000100`: these ten seconds are sent again. Repeat for as long as you
   like. (`4c` is always the end of a record, which is what both must be.)
4. `R 50` counts bytes thrown away, here for a bad CRC. It must stay **zero**.

**A trap.** If you try the other phases, 2 will most likely pass as well. It is wrong all
the same: with a slow FPGA and a slow memory together it misses by 1.9 ns, which a warm
board may show and your desk will not. Keep 3 unless 3 itself fails.

Then warm the board gently to about 60 C and repeat. Take the battery off first.

## 9. Everything together

Press reset, set it all up again, and let headstage, both sensors, card and ESP run for
an hour. At the end these must be zero:
`13`, `17`, `18`, `43`, `4e`, `50`, `52`, `59`, `5d`, `6e`, `7b`.

Then stop the wireless side for 30 seconds and let it come back. `59` rises, `58` rises by
at least as many, and `7b` stays zero: nothing was lost. (The buffer holds 59 seconds of
raw data at 2,000 samples a second. Longer than that and `7b` counts what is gone.)

## What to write down for the design

Each of these replaces an assumption that is in the design today:

- the supply currents in steps 1, 4 and 9 (`reports/power.md` has only estimates),
- the good phases for each cable length and `SPI_DIV`,
- byte 2 of the PSRAM identity,
- which way the card switch works,
- the true rate of the magnetometer,
- the card models tried and their longest wait.
