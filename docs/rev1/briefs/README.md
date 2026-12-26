# Build briefs

One file per work package of the Mac session (`../PLAN.md` lists the packages).
Each was written before its package was built: it fixes the ports, the
behaviour in corner cases, the test plan and the deliberate breakages the
testbench must catch.

**A brief is a record of what the builder was asked for, not a reference.**
Review and later packages changed details, and a brief is not always brought up
to date. Where a brief and one of these differ, these win, in this order:

1. the code and its testbench,
2. `../DESIGN.md` (how the modules fit), `../CODEC.md` (the codec, bit for
   bit) and `../REGISTERS.md` (the register map, generated),
3. the brief.

| Brief | Package | Known to be behind the code |
|---|---|---|
| `C1.md` | codec definition and Python reference | see the note at its top |
| `C2.md` | `fast_codec`, wired into `emg_stage` | section 3.4 leaves out one long path (payload block RAM, `s_data` multiplexer, `rec_mux` source multiplexer, `crc32_byte`, CRC register); row B8 and the `--need dropped=` count are one step behind the manifest |
| `M1A.md` | `CS_HOLD`, the extension bus of `ctrl_regs` | |
| `M1B.md` | board top (interim core) and `port_sel` | see the note at its top; the core part is replaced by `M7B.md` |
| `M2.md` | `crc32_byte`, `rec_mux`, `emg_stage` | see the note at its top |
| `M3.md` | `psram_qpi` and the PSRAM model | a few names; `rd_phase` resets to 3 (`DESIGN.md` 5.2) |
| `M4.md` | the ring: `ring_wr`, `ring_rd`, `ring_arb`, `ring_top` | the builder's deviations are listed in the header of each file |
| `M6A.md` | `backchan_rx` | |
| `M6B.md` | `stream_ctrl` | |
| `M7A.md` | `rev1_regs` and `REGISTERS.md` | the `r_wr` row, a missing `ro_pat` row, and section 7 item 11 on where status is registered (the RTL header is right) |
| `M7B.md` | `rev1_core`, the final board top, the end-to-end test | |

`link_tx` (M5), `sd_spi_writer` (D1) and `sens_reader` (D2) were built by the
desktop session and have no brief here; `../DESIGN.md` sections 5.4 to 5.6 and
`../status/desktop.md` describe them.
