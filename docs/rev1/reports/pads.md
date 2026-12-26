# Pin timing against the outside chips

Answers the open point in `DESIGN.md` about the PSRAM at 48 MHz. **The desktop
session owns this file.**

The figures are Vivado 2025.2's, from the routed interim board (58b46cf), slowest
corner for "latest", fastest for "earliest". They will not move when the core
changes: every bus flip-flop sits inside its pad. They are the FPGA's share only.
Trace length, the outside chip at its datasheet limits and the slope of the signal
at the far end have to be added, and nothing here has been measured.

*Out* is from the clock edge to the signal at the pin. *In* is from the pin to the
flip-flop, set-up included. *Loop* is both, slowest corner: what the FPGA itself
takes out of a round trip.

| Bus | Out | In | Loop |
|---|---|---|---|
| PSRAM, ESP, card, sensors (3.3 V) | 3.7 to 3.8 ns | 1.4 ns | **5.1 ns** |
| Headstage (LVDS) | 1.9 ns | 0.9 ns | **2.8 ns** |

Between the lines of one bus: at most 0.1 ns in the slow corner and 0.4 ns in the
fast one (data ahead of clock).

## PSRAM read: 48 MHz closes, at `rd_phase` 3 only

`t` is the trace delay from the FPGA to the memory, one way (about 0.07 ns per cm).
0.2 ns is taken off for clock jitter and skew. The memory gives its data at most 7 ns after
the falling clock edge and holds it 1.5 ns after the next one.

| Clock | `rd_phase` | Early side: data there in time | Late side: data still there |
|---|---|---|---|
| **48 MHz** | 2 | **-1.9 ns**, fails | |
| **48 MHz** | **3** | **8.5 ns - 2t** | **2.9 ns + 2t** |
| **48 MHz** | 4 | | **-7.5 ns + 2t**, fails |
| 24 MHz | 3 | 18.9 ns - 2t | 13.4 ns + 2t |

- **The default `rd_phase` 3 is right for both speeds**, with room on both sides for
  any trace this board can have. No change of phase is needed when `fast` changes.
- **A trap for the bench sweep.** `rd_phase` 2 misses by only 1.9 ns, and that is
  with a slow FPGA and a slow memory together. On a desk at room temperature it will
  very likely pass, so a sweep may show 2 and 3 as equally good. Take 3.
- For writes the data changes half a clock (10.4 ns) before the rising edge. The
  memory needs 2.5 ns before it and 2 ns after it, and 10 ns are there on each side.
- What is not covered: the clock line drives two chips, and ringing or a slow edge
  there is a matter of the layout. The line test in `psram_qpi` and a long
  write-and-read-back on the board are the proof.

## The card

12 MHz (`FAST_DIV` 4): 62.5 ns from the falling clock edge to the sample, of which
the FPGA takes 5.1 ns and the card at most 14 ns. 43 ns are left.

**Do not go to 24 MHz** (`FAST_DIV` 2) with this scheme. Only 20.8 ns are there, and
1.7 ns would be left for the traces, the socket and jitter. It works in simulation,
where the core's bench uses it to save time.

## The headstage

From a clock edge at our pin flip-flop to MISO back in our pin flip-flop: 2.8 ns for
the FPGA, up to 12 ns for the RHD2164 and the cable twice: 14.8 ns + 2t, plus the two
clocks (20.8 ns) the pin flip-flops cost. `PHASE_SELECT` takes it up in steps of a
quarter SPI bit, which is `SPI_DIV` + 1 clocks: 41.7 ns at `SPI_DIV` 3 (the default)
and 20.8 ns at 1. With roughly 5 ns per metre each way, 1 m of cable is a quarter to
half a step. So at the default speed the setting will rarely change with the cable, at
`SPI_DIV` 1 it may, and it is worth a sweep for each cable length.

## The ESP

The data lines change on the falling clock edge and sit still around the rising one:
20.8 ns on each side at the fastest setting (`qspi_div` 2, 24 MHz), 62.5 ns at the
default 8 MHz. The FPGA's own spread is 0.4 ns, so the limit is the ESP's.
