#!/usr/bin/env python3
"""Generate the Rev1 register map (registers 40 to 7F) from one table.

The table below is the only place where an address, a bit position or a reset
value of the Rev1 register block is written down. Three files come from it:

    fpga/rtl/rev1/rev1_regs_map.svh   constants rev1_regs.sv includes
    fpga/sim/tb_rev1_regs_walk.svh    the DUT instance and the walk list
    docs/rev1/REGISTERS.md            the map for host and firmware authors

rev1_regs.sv itself is written by hand, so --check also reads its port list and
compares it with the table: name, direction, width and order.

Usage:
    python3 tools/rev1/gen_rev1_regs.py              write the generated files
    python3 tools/rev1/gen_rev1_regs.py --check      exit 1 if one is stale, or
                                                     the ports do not match
    ... --root DIR                                   work on DIR instead
"""
import argparse
import pathlib
import re
import sys

SCRIPT = "tools/rev1/gen_rev1_regs.py"
ROOT = pathlib.Path(__file__).resolve().parent.parent.parent

MAP_FILE = "fpga/rtl/rev1/rev1_regs_map.svh"
WALK_FILE = "fpga/sim/tb_rev1_regs_walk.svh"
DOC_FILE = "docs/rev1/REGISTERS.md"
RTL_FILE = "fpga/rtl/rev1/rev1_regs.sv"

FIRST_ADDR = 0x40
LAST_ADDR = 0x7F
CLK_HZ = 96_000_000


# ---------------------------------------------------------------------------
# The table. A field is (port, high bit, low bit, kind, reset, minimum, text).
# Kinds: rw = setting, stb = write-1 strobe, ro = status input.
# ---------------------------------------------------------------------------
def rw(name, hi, lo, text, reset=0, minimum=None, ticks=False):
    return dict(name=name, hi=hi, lo=lo, kind="rw", reset=reset,
                minimum=minimum, text=text, ticks=ticks)


def stb(name, bit, text):
    return dict(name=name, hi=bit, lo=bit, kind="stb", reset=0,
                minimum=None, text=text, ticks=False)


def ro(name, hi, lo, text):
    return dict(name=name, hi=hi, lo=lo, kind="ro", reset=0,
                minimum=None, text=text, ticks=False)


def word(name, text):
    """A read-only register that is one 32-bit value."""
    return ro(name, 31, 0, text)


def reg(addr, name, *fields):
    return dict(addr=addr, name=name, fields=list(fields))


GROUPS = [
    ("core and EMG", [
        reg(0x40, "CORE_CTRL",
            rw("stream_en", 0, 0, "1: records may leave: `stream_ctrl.enable` and `link_tx.enable`"),
            rw("bc_en", 1, 1, "1: listen to messages from the ESP (`backchan_rx.enable`)"),
            rw("port_ovr_en", 4, 4, "1: `port_ovr` picks the headstage port, the switch is ignored"),
            rw("port_ovr", 6, 5, "0 to 3 = port A to D"),
            stb("clr_counters", 8, "zero the counters of `ring_top`, `stream_ctrl`, `backchan_rx`"),
            stb("clr_emg", 9, "`emg_stage.clear`: zero its counters, restart `seq` and the codec")),
        reg(0x41, "EMG_CTRL",
            rw("codec_en", 0, 0, "1: codec on"),
            rw("key_interval", 31, 16, "samples per keyframe; 0 and 1 = every sample", reset=256)),
        reg(0x42, "CORE_STAT",
            ro("active_port", 1, 0, "headstage port in use"),
            ro("link_pin", 4, 4, "level of `sdio_d[2]`, synchronised, not inverted"),
            ro("link_busy", 5, 5, "`link_tx.busy`")),
        reg(0x43, "EMG_OVERRUNS", word("emg_overruns", "samples dropped before the codec")),
        reg(0x44, "EMG_KEYFRAMES", word("emg_keyframes", "keyframes offered")),
        reg(0x45, "EMG_FALLBACKS",
            word("emg_raw_fallbacks", "samples sent raw because the coded form was too long")),
        reg(0x46, "EMG_SEQ", word("emg_seq", "`seq` the next EMG record will get")),
    ]),
    ("ring memory", [
        reg(0x48, "RING_CTRL",
            rw("psram_fast", 0, 0, "PSRAM bus: 0 = 24 MHz, 1 = 48 MHz"),
            rw("psram_rd_phase", 7, 4, "PSRAM read sampling delay, clocks", reset=3),
            rw("ring_ovr_en", 8, 8, "1: use `ring_ovr` instead of the start-up result. "
                                    "Taken only while stopped; empties the ring"),
            rw("ring_ovr", 13, 12, "chips to use, one bit each; a chip that failed its "
                                   "identity check is never used", reset=3)),
        reg(0x49, "RING_STAT",
            ro("ring_ready", 0, 0, "records are being taken"),
            ro("ring_tested", 1, 1, "the line test has finished"),
            ro("ring_half", 2, 2, "chips used as 8 MB parts"),
            ro("psram_init_done", 3, 3, "start-up has been tried on every chip"),
            ro("psram_chip_ok", 5, 4, "identity check passed, per chip"),
            ro("ring_chips", 7, 6, "chips in use"),
            ro("ring_test_fail", 9, 8, "identity right but line test failed, per chip"),
            ro("ring_bytes_log2", 16, 12, "log2 of the ring size in bytes; 0 = no ring"),
            ro("rda_busy", 20, 20, "reader A (backfill) runs"),
            ro("rdb_busy", 21, 21, "reader B (card) runs")),
        reg(0x4A, "PSRAM_ID0", ro("psram_id0", 23, 0, "chip 0 identity, byte 0 lowest")),
        reg(0x4B, "PSRAM_ID1", ro("psram_id1", 23, 0, "chip 1 identity, byte 0 lowest")),
        reg(0x4C, "WR_DONE_OFF",
            word("wr_done_off", "end of the last record completely in the ring")),
        reg(0x4D, "OLDEST_OFF", word("oldest_off", "oldest offset still worth asking for")),
        reg(0x4E, "RING_DROPS", word("ring_drops", "records the ring did not take")),
        reg(0x4F, "RDA_CUR", word("rda_cur", "reader A: everything before this was sent or lost")),
        reg(0x50, "RDA_LOST", word("rda_lost", "reader A: bytes skipped")),
        reg(0x51, "RDB_CUR", word("rdb_cur", "reader B: everything before this was sent or lost")),
        reg(0x52, "RDB_LOST",
            word("rdb_lost", "reader B: bytes skipped, so missing on the card")),
    ]),
    ("ESP link", [
        reg(0x54, "LINK_CTRL",
            rw("xfer_recs", 3, 0, "live records per transfer; 1 = lowest delay. 0 is stored as 1",
               reset=5, minimum=1),
            rw("xfer_fixed", 4, 4, "1: pad every transfer to 1,420 bytes"),
            rw("qspi_div", 15, 8, "ESP bus clock = 96 MHz / (2 x this). 0 and 1 are stored as 2",
               reset=6, minimum=2)),
        reg(0x55, "XFER_TIMEOUT",
            rw("xfer_timeout", 31, 0, "ticks after which a part-filled transfer goes out. "
               "0 = never: a part-filled transfer then waits until later records fill it, "
               "the tail of a backfill included",
               reset=480_000, ticks=True)),
        reg(0x56, "XFERS_SENT", word("xfers_sent", "transfers sent")),
        reg(0x57, "RECS_LIVE", word("recs_live", "live records sent")),
        reg(0x58, "RECS_BACKFILL", word("recs_backfill", "backfill records sent")),
        reg(0x59, "LIVE_DROPS", word("live_drops", "live records not taken by the link")),
        reg(0x5A, "BYTES_SENT", word("bytes_sent", "bytes sent")),
        reg(0x5B, "BC_GOOD", word("bc_msgs_good", "messages from the ESP accepted")),
        reg(0x5C, "BC_UNKNOWN", word("bc_msgs_unknown", "good messages of an unknown type")),
        reg(0x5D, "BC_ERRS",
            ro("bc_err_crc", 15, 0, "messages with a wrong CRC, low 16 bits"),
            ro("bc_err_frame", 31, 16, "framing errors, low 16 bits")),
    ]),
    ("card", [
        reg(0x5F, "SD_CTRL",
            rw("sd_enable", 0, 0, "1: card interface on"),
            rw("sd_cd_inv", 1, 1, "card detect: 0 = low means present, 1 = high means present"),
            stb("sd_init_go", 8, "run card start-up; clears the error code. Ignored without a "
                                 "sign unless `sd_enable` is 1 (this write may set it) and "
                                 "`sd_busy` is 0"),
            stb("sd_sector_load", 9,
                "next sector to write <= `SD_SECTOR_IN`; ignored while a session is open")),
        reg(0x60, "SD_SECTOR_IN",
            rw("sd_sector_in", 31, 0, "sector for `sd_sector_load`", reset=2048)),
        reg(0x61, "SD_STAT",
            ro("sd_card_present", 0, 0, "a card is in the socket"),
            ro("sd_init_ok", 1, 1, "start-up succeeded"),
            ro("sd_is_sdhc", 2, 2, "the card is block addressed"),
            ro("sd_busy", 3, 3, "`sd_spi_writer.busy`"),
            ro("sd_sess_open", 4, 4, "a session is open"),
            ro("sd_err_code", 15, 8, "error code, table below")),
        reg(0x62, "SD_NEXT_SECTOR", word("sd_next_sector", "next sector to be written")),
        reg(0x63, "SD_WRITTEN", word("sd_sectors_written", "sectors written")),
        reg(0x64, "SD_MAX_BUSY", word("sd_max_busy_ticks", "longest wait for the card, ticks")),
    ]),
    ("sensors", [
        reg(0x66, "SENS_CTRL",
            rw("imu_en", 0, 0, "IMU on"),
            rw("mag_en", 1, 1, "magnetometer on"),
            rw("imu_clkin_en", 2, 2, "1: 32 kHz clock to the IMU. Needs a new `sens_init_go`"),
            stb("sens_init_go", 8, "run the set-up lists of the enabled devices")),
        reg(0x67, "IMU_PERIOD",
            rw("imu_period", 31, 0, "ticks between IMU reads; 0 = on its interrupt", ticks=True)),
        reg(0x68, "MAG_PERIOD",
            rw("mag_period", 31, 0, "ticks between magnetometer reads; 0 = on its interrupt",
               ticks=True)),
        reg(0x69, "SENS_WD",
            rw("sens_wd_ticks", 31, 0, "interrupt mode: read anyway after this long; 0 = off",
               reset=4_800_000, ticks=True)),
        reg(0x6A, "SENS_PT",
            rw("pt_wdata", 7, 0, "byte to write"),
            rw("pt_reg", 15, 8, "sensor register; bit 7 is ignored"),
            rw("pt_dev", 16, 16, "0 IMU, 1 magnetometer"),
            rw("pt_read", 17, 17, "1 read, 0 write"),
            stb("pt_go", 24, "do the access described by this same write")),
        reg(0x6B, "SENS_STAT",
            ro("imu_id", 7, 0, "IMU identity byte"),
            ro("mag_id", 15, 8, "magnetometer identity byte"),
            ro("pt_rdata", 23, 16, "byte read by the last pass-through read"),
            ro("imu_id_ok", 24, 24, "IMU identity as expected"),
            ro("mag_id_ok", 25, 25, "magnetometer identity as expected"),
            ro("sens_init_done", 26, 26, "set-up finished"),
            ro("pt_busy", 27, 27, "a pass-through access is waiting or running")),
        reg(0x6C, "IMU_COUNT", word("imu_count", "IMU readings")),
        reg(0x6D, "MAG_COUNT", word("mag_count", "magnetometer readings")),
        reg(0x6E, "SENS_ERRS",
            ro("sens_overruns", 15, 0,
               "readings dropped, the last was still waiting; low 16 bits"),
            ro("sens_timeouts", 31, 16, "reads started by the watchdog; low 16 bits")),
    ]),
    ("stream_ctrl", [
        reg(0x70, "SC_CTRL",
            rw("link_src", 1, 0,
               "link is up: 0 always, 1 by LINK message, 2 by the link pin, 3 as 0"),
            rw("link_pin_inv", 2, 2, "0: pin low = up, 1: pin high = up"),
            rw("sd_mode", 5, 4, "card: 0 off, 1 record everything, 2 spill, 3 as 0"),
            stb("rng_go", 8, "send `RNG_FROM` to `RNG_TO` again, as a RANGE message would")),
        reg(0x71, "SPILL_TICKS",
            rw("spill_ticks", 31, 0, "how long the link must be down (or up again) before a "
                                     "spill session opens (or closes)",
               reset=96_000_000, ticks=True)),
        reg(0x72, "STATUS_PERIOD",
            rw("status_period", 31, 0, "ticks between STATUS records; 0 = never", ticks=True)),
        reg(0x73, "RNG_FROM", rw("rng_from", 31, 0, "first offset for `rng_go`")),
        reg(0x74, "RNG_TO", rw("rng_to", 31, 0, "end offset for `rng_go`, not included")),
        reg(0x75, "SC_STATE", word("sc_state", "state word, table below")),
        reg(0x76, "ACK_OFF", word("ack_off", "last ACK accepted")),
        reg(0x77, "BF_FROM", word("bf_from", "backfill range, start")),
        reg(0x78, "BF_TO", word("bf_to", "backfill range, end")),
        reg(0x79, "Q_FROM", word("q_from", "waiting range, start")),
        reg(0x7A, "Q_TO", word("q_to", "waiting range, end")),
        reg(0x7B, "BACKFILL_LOST", word("backfill_lost", "bytes that can no longer be sent")),
        reg(0x7C, "SC_RANGES",
            ro("n_ranges", 15, 0, "ranges taken, low 16 bits"),
            ro("n_ignored", 31, 16, "messages not acted on, low 16 bits")),
        reg(0x7D, "SC_CUTS",
            ro("n_clipped", 15, 0, "ranges cut, low 16 bits"),
            ro("n_replaced", 31, 16, "waiting ranges overwritten, low 16 bits")),
        reg(0x7E, "SC_SESSIONS",
            ro("n_sess", 15, 0, "card sessions opened, low 16 bits"),
            ro("n_sess_err", 31, 16, "card sessions that ended in an error, low 16 bits")),
    ]),
]

# The state word of stream_ctrl (SC_STATE).
STATE_BITS = [
    ("0", "`link_en`: sending to the ESP makes sense"),
    ("1", "`esp_ready`"),
    ("2", "`src_up`: the link's source says up, whatever `stream_en` is"),
    ("3", "streaming is on (`stream_en`)"),
    ("4", "`bf_pending`: the backfill range is not empty"),
    ("5", "reader A is running"),
    ("6", "`q_pending`: a range is waiting"),
    ("7", "`ring_ready`"),
    ("9:8", "`ring_chips`"),
    ("10", "`ring_half`"),
    ("11", "`ring_tested`"),
    ("13:12", "`ring_test_fail`"),
    ("15:14", "`sd_mode`"),
    ("18:16", "card state: 0 off, 1 opening, 2 recording, 3 tail (streaming stopped, "
              "last records going out), 4 stopping, 5 closing, 6 draining"),
    ("19", "`card_present`"),
    ("20", "`sd_init_ok`"),
    ("21", "`sess_open`"),
    ("22", "`down_long`: the link has been down longer than `spill_ticks`"),
    ("23", "`time_known`: a TIME message has set the clock"),
    ("31:24", "`sd_err`, the card error code"),
]

# The error codes in the header of sd_spi_writer.sv.
SD_ERRORS = [
    (0, "none"),
    (1, "no card at start-up"),
    (2, "CMD0: the card never answered \"idle\""),
    (3, "CMD8: no answer or a wrong echo"),
    (4, "CMD8 illegal: an old (version 1) card"),
    (5, "CMD55/ACMD41: error bits, or not ready in time"),
    (6, "CMD58: the OCR could not be read"),
    (7, "the card is not block addressed (standard capacity)"),
    (8, "CMD25 refused"),
    (9, "a data block was rejected for its CRC"),
    (10, "write error, or CMD13 status not zero after a multi-sector write"),
    (11, "busy for too long"),
    (12, "card removed"),
    (13, "unintelligible data response"),
]


def registers():
    return [r for _, regs in GROUPS for r in regs]


def is_ro(r):
    return all(f["kind"] == "ro" for f in r["fields"])


def width(f):
    return f["hi"] - f["lo"] + 1


def mask(r, kind):
    m = 0
    for f in r["fields"]:
        if f["kind"] == kind:
            m |= ((1 << width(f)) - 1) << f["lo"]
    return m


def reset_word(r):
    v = 0
    for f in r["fields"]:
        v |= f["reset"] << f["lo"]
    return v


def bits(f):
    return str(f["lo"]) if f["hi"] == f["lo"] else f"{f['hi']}:{f['lo']}"


# ---------------------------------------------------------------------------
# Self-check of the table, on every run.
# ---------------------------------------------------------------------------
def table_faults():
    faults = []
    addrs, reg_names, ports = set(), set(), set()
    for r in registers():
        a, n = r["addr"], r["name"]
        if not FIRST_ADDR <= a <= LAST_ADDR:
            faults.append(f"{n}: address {a:02X} is outside 40 to 7F")
        if a in addrs:
            faults.append(f"{n}: address {a:02X} is used twice")
        addrs.add(a)
        if n in reg_names:
            faults.append(f"register name {n} is used twice")
        reg_names.add(n)
        used = 0
        for f in r["fields"]:
            p = f["name"]
            if p in ports:
                faults.append(f"port name {p} is used twice")
            ports.add(p)
            if not 0 <= f["lo"] <= f["hi"] <= 31:
                faults.append(f"{n}.{p}: bits {f['hi']}:{f['lo']} leave the word")
                continue
            m = ((1 << width(f)) - 1) << f["lo"]
            if used & m:
                faults.append(f"{n}.{p}: overlaps another field")
            used |= m
            if f["kind"] == "stb" and width(f) != 1:
                faults.append(f"{n}.{p}: a strobe must be 1 bit")
            if not 0 <= f["reset"] < (1 << width(f)):
                faults.append(f"{n}.{p}: reset {f['reset']} does not fit")
            if f["minimum"] is not None:
                if not 0 <= f["minimum"] < (1 << width(f)):
                    faults.append(f"{n}.{p}: minimum {f['minimum']} does not fit")
                if f["reset"] < f["minimum"]:
                    faults.append(f"{n}.{p}: reset is below the minimum")
        kinds = {f["kind"] for f in r["fields"]}
        if "ro" in kinds and len(kinds) > 1:
            faults.append(f"{n}: RO fields mixed with other kinds")
    for i, (title, regs) in enumerate(GROUPS):
        order = [r["addr"] for r in regs]
        if order != sorted(order):
            faults.append(f"group {title}: registers are not in address order")
        nxt = GROUPS[i + 1][1][0]["addr"] if i + 1 < len(GROUPS) else LAST_ADDR + 1
        if nxt <= max(order):
            faults.append(f"group {title}: the next group starts inside it")
        elif all(a in addrs for a in range(max(order) + 1, nxt)):
            faults.append(f"group {title}: no spare address")
    return faults


# ---------------------------------------------------------------------------
# rev1_regs_map.svh
# ---------------------------------------------------------------------------
def banner(what):
    bar = "// " + "=" * 76
    return [bar, f"// GENERATED by {SCRIPT} -- DO NOT EDIT"] + \
           [f"// {line}" for line in what] + [bar]


def gen_map():
    out = banner([
        "Register addresses, reset values, write masks, field positions and minimums",
        "of the Rev1 register block. Included inside the module body of rev1_regs.sv.",
    ])
    for title, regs in GROUPS:
        out += ["", f"// ---- {title} ----"]
        for r in regs:
            x = r["name"]
            out.append(f"localparam logic [7:0]  A_{x:<18} = 8'h{r['addr']:02X};")
            if not is_ro(r):
                out.append(f"localparam logic [31:0] RST_{x:<16} = 32'h{reset_word(r):08X};")
                out.append(f"localparam logic [31:0] WM_{x:<17} = 32'h{mask(r, 'rw'):08X};")
            for f in r["fields"]:
                key = f"{x}_{f['name'].upper()}"
                out.append(f"localparam int F_{key:<36} = {f['lo']};")
                if f["minimum"] is not None:
                    out.append(f"localparam int MIN_{key:<34} = {f['minimum']};")
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------------------
# tb_rev1_regs_walk.svh
# ---------------------------------------------------------------------------
def gen_walk():
    regs = registers()
    out = banner([
        "The DUT instance and the walk list of tb_rev1_regs. Included in the body of",
        "the bench, after clk, rst_n, the bus nets, pv, sv and drv are declared.",
        "Word i of pv, sv and drv is register 40 + i, at bits [32*i +: 32].",
    ])
    n_rw = sum(not is_ro(r) for r in regs)
    n_stb = sum(f["kind"] == "stb" for r in regs for f in r["fields"])
    out += ["",
            f"localparam integer WALK_N_MAPPED = {len(regs)};",
            f"localparam integer WALK_N_RW     = {n_rw};",
            f"localparam integer WALK_N_RO     = {len(regs) - n_rw};",
            f"localparam integer WALK_N_STB    = {n_stb};",
            "",
            "rev1_regs u_dut ("]
    conns = [f"    .{p:<20}({p})"
             for p in ("clk", "rst_n", "ext_wr", "ext_rd", "ext_addr",
                       "ext_wdata", "ext_ack", "ext_rdata")]
    vec = {"rw": "pv", "stb": "sv", "ro": "drv"}
    for r in regs:
        for f in r["fields"]:
            base = 32 * (r["addr"] - FIRST_ADDR) + f["lo"]
            conns.append(f"    .{f['name']:<20}({vec[f['kind']]}[{base} +: {width(f)}])")
    out.append(",\n".join(conns))
    out.append(");")

    def func(name, w, default, values):
        lines = ["", f"function [{w - 1}:0] {name}(input [5:0] i);",
                 "    case (i)"]
        for r in regs:
            v = values(r)
            if v is not None:
                lines.append(f"        6'd{r['addr'] - FIRST_ADDR}: {name} = {v};")
        lines += [f"        default: {name} = {default};",
                  "    endcase",
                  "endfunction"]
        return lines

    def word_of(value):
        return lambda r: f"32'h{value(r):08X}" if value(r) else None

    out += func("walk_kind", 2, "2'd0", lambda r: "2'd2" if is_ro(r) else "2'd1")
    out += func("walk_reset", 32, "32'd0", word_of(reset_word))
    out += func("walk_rwmask", 32, "32'd0", word_of(lambda r: mask(r, "rw")))
    out += func("walk_stbmask", 32, "32'd0", word_of(lambda r: mask(r, "stb")))
    out += func("walk_romask", 32, "32'd0", word_of(lambda r: mask(r, "ro")))

    out += ["",
            "// What the register holds after d is written, minimums applied.",
            "function [31:0] walk_store(input [5:0] i, input [31:0] d);",
            "    reg [31:0] v;",
            "    begin",
            "        v = d & walk_rwmask(i);",
            "        case (i)"]
    for r in regs:
        mins = [f for f in r["fields"] if f["minimum"] is not None]
        if not mins:
            continue
        out.append(f"            6'd{r['addr'] - FIRST_ADDR}: begin")
        for f in mins:
            sl = f"v[{f['hi']}:{f['lo']}]"
            lit = f"{width(f)}'d{f['minimum']}"
            out.append(f"                if ({sl} < {lit}) {sl} = {lit};")
        out.append("            end")
    out += ["            default: ;",
            "        endcase",
            "        walk_store = v;",
            "    end",
            "endfunction"]
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------------------
# REGISTERS.md
# ---------------------------------------------------------------------------
def addr_of(name):
    return next(r["addr"] for r in registers() if r["name"] == name)


def bit_of(port):
    return next(f["lo"] for r in registers() for f in r["fields"] if f["name"] == port)


def val(**fields):
    """The word with these fields set, as eight hex digits."""
    v = 0
    for port, x in fields.items():
        v |= x << bit_of(port)
    return f"{v:08x}"


def W(name, **fields):
    return f"`W {addr_of(name):02x} {val(**fields)}`"


def R(name):
    return f"`R {addr_of(name):02x}` (`{name}`)"


def duration(ticks):
    ms = ticks * 1000 / CLK_HZ
    if ms >= 1000:
        return f"{ms / 1000:g} s"
    return f"{ms:g} ms"


def reset_text(r):
    v = reset_word(r)
    text = f"`{v:08x}`"
    f = r["fields"][0]
    if width(f) == 32 and v:
        if f["ticks"]:
            text += f" = {v:,} ticks ({duration(v)})"
        else:
            text += f" = {v:,}"
    return text


def gen_doc():
    out = [
        f"<!-- GENERATED by {SCRIPT} -- DO NOT EDIT -->",
        "",
        "# Rev1 registers `40` to `7F`",
        "",
        "For the authors of host software and ESP firmware. These are the registers of the",
        "Rev1 board's own modules. Registers `00` to `2B` are unchanged and are described in",
        "`CONTRACTS.md` section 4.",
        "",
        "Text lines over the debug UART, 115,200 baud 8N1:",
        "",
        "```",
        "R aa           ->  aa=vvvvvvvv",
        "W aa vvvvvvvv  ->  ok",
        "```",
        "",
        "Anything that is refused answers `err`.",
        "",
        "## Rules",
        "",
        "- **RW** register: holds settings, and may also hold strobe bits. A write stores the",
        "  setting bits, ignores all other bits, and answers `ok`. A write replaces every",
        "  setting in the register. A read gives the settings; strobe bits and unused bits",
        "  read 0.",
        "- **W1 strobe** bit: writing 1 gives one pulse. Writing 0 does nothing. So reading a",
        "  register, changing a bit and writing it back never fires one.",
        "- **RO** register: a read gives the value at that moment. Unused bits read 0. A write",
        "  answers `err` and changes nothing.",
        "- An address not in the map answers `err` to a read and to a write.",
        "- **Minimum**: `xfer_recs` and `qspi_div` store their minimum when a smaller value is",
        "  written, and still answer `ok`.",
        "",
        "## Map",
        "",
        "A tick is one period of the 96 MHz clock. Field names are the port names of",
        "`rev1_regs`.",
    ]
    for title, regs in GROUPS:
        out += ["", f"### {title}", "",
                "| Addr | Name | Access | Reset | Bits | Field | Meaning |",
                "|---|---|---|---|---|---|---|"]
        for r in regs:
            for i, f in enumerate(r["fields"]):
                first = i == 0
                access = {"ro": "RO", "rw": "RW", "stb": "W1 strobe"}[f["kind"]]
                if f["kind"] == "rw" and is_ro(r):
                    access = "RO"
                text = f["text"]
                if f["reset"] and width(f) < 32:
                    text += f". Reset {f['reset']:,}"
                out.append("| {} | {} | {} | {} | {} | `{}` | {} |".format(
                    f"`{r['addr']:02X}`" if first else "",
                    f"`{r['name']}`" if first else "",
                    access,
                    reset_text(r) if first and not is_ro(r) else "",
                    bits(f), f["name"], text))
    used = {r["addr"] for r in registers()}
    spare = ", ".join(f"`{a:02X}`" for a in range(FIRST_ADDR, LAST_ADDR + 1) if a not in used)
    out += ["", f"Spare addresses (they answer `err`): {spare}."]

    out += ["", f"## State word (`{addr_of('SC_STATE'):02X}`, `SC_STATE`)", "",
            "| Bits | Meaning |", "|---|---|"]
    out += [f"| {b} | {t} |" for b, t in STATE_BITS]

    out += ["", f"## Card error codes (`{addr_of('SD_STAT'):02X}` bits 15:8)", "",
            "The code stays until `sd_init_go`; the first one wins; no session opens while it",
            "is not 0.", "",
            "| Code | Meaning |", "|---|---|"]
    out += [f"| {c} | {t} |" for c, t in SD_ERRORS]

    out += [
        "", "## How to", "",
        "A write replaces every setting of its register, so the values below assume the",
        "other settings of that register are at their reset values. If they are not, keep",
        "them in the word.",
        "",
        "### Start streaming",
        "",
        "1. Write the settings first (rate, codec, card, link).",
        f"2. {W('CORE_CTRL', stream_en=1)} (`stream_en`; "
        f"{W('CORE_CTRL', stream_en=1, bc_en=1)} to hear the ESP as well).",
        "3. `W 00 00000001` (`CTRL.run`).",
        "",
        "### Record on the card",
        "",
        f"1. Only if the card-detect switch works the other way round: "
        f"{W('SD_CTRL', sd_cd_inv=1)}, and keep `sd_cd_inv` set in the writes below. A changed",
        "   polarity takes about 1 ms (debounce) to show, so do not start the card in that",
        "   same write.",
        f"2. {R('SD_STAT')}: check `sd_card_present` (bit 0).",
        f"3. {W('SD_CTRL', sd_enable=1, sd_init_go=1)} (`sd_enable` with `sd_init_go`).",
        f"4. Read `SD_STAT` until `sd_init_ok` (bit 1) is 1. An error code in bits 15:8 means",
        "   start-up failed.",
        f"5. Optionally choose where to write: `W {addr_of('SD_SECTOR_IN'):02x} <sector>`, then "
        f"{W('SD_CTRL', sd_enable=1, sd_sector_load=1)}.",
        f"6. Set `sd_mode`: {W('SC_CTRL', sd_mode=1)} records everything, "
        f"{W('SC_CTRL', sd_mode=2)} spills. Sessions open only while",
        "   `stream_en` is 1.",
        "",
        "### Sensors",
        "",
        f"1. {W('SENS_CTRL', imu_en=1, mag_en=1, sens_init_go=1)} (enables with `sens_init_go`).",
        f"2. Read `SENS_STAT` (`R {addr_of('SENS_STAT'):02x}`) until `sens_init_done` (bit 26) is 1.",
        "3. A device enabled later, or a change of `imu_clkin_en`, needs a new `sens_init_go`.",
        "",
        "### Send a range again",
        "",
        f"1. `W {addr_of('RNG_FROM'):02x} <from>`, `W {addr_of('RNG_TO'):02x} <to>`. "
        "Both offsets must be record boundaries.",
        f"2. {W('SC_CTRL', rng_go=1)} (`rng_go`; add the other settings of `SC_CTRL`).",
        "",
        "### PSRAM at 48 MHz, and the read phase",
        "",
        "Change these only while streaming, sampling and sensors are stopped. The phase",
        "acts at once on the next burst.",
        "",
        f"1. {W('RING_CTRL', psram_fast=1, psram_rd_phase=3, ring_ovr=3)} (48 MHz, phase 3).",
        "",
        "### Ring override",
        "",
        "It is taken only while stopped and both readers are idle, and it empties the ring.",
        "",
        f"1. {W('RING_CTRL', ring_ovr_en=1, ring_ovr=1, psram_rd_phase=3)} (chip 0 alone).",
        f"2. Read `RING_STAT` (`R {addr_of('RING_STAT'):02x}`): `ring_chips` and `ring_ready`.",
        "",
        "## Pass-through warnings",
        "",
        f"A sensor register is reached through `SENS_PT` (`{addr_of('SENS_PT'):02X}`). For",
        f"example {W('SENS_PT', pt_go=1, pt_read=1, pt_reg=0x75)} reads IMU register `75h`; the",
        "byte is then in `SENS_STAT` bits 23:16.",
        "",
        "- (a) A write to the IMU's bank register `76h` moves the sample reads to the wrong",
        "  bank until `76h` is written back to 0: do both.",
        "- (b) A write that resets the IMU, or that touches `7Bh` in bank 1, can make pin 9",
        "  an output while the FPGA drives it: run `sens_init_go` after a reset and leave",
        "  `7Bh` alone.",
        "- (c) `pt_go` while `pt_busy` is 1 is ignored without a sign, and during set-up an",
        "  access waits until set-up ends: read `SENS_STAT` until `pt_busy` is 0 first, and",
        "  again before using `pt_rdata`.",
        "- (d) The magnetometer's control registers cannot be read back.",
        "- (e) Nothing is served before the set-up has run once after reset: an access",
        "  written earlier waits, with `pt_busy` at 1, until it has. With no sensor in use,",
        f"  first write {W('SENS_CTRL', sens_init_go=1)} and wait for `sens_init_done`",
        "  (`SENS_STAT` bit 26).",
        "",
        "## Reading several words",
        "",
        "Each word is taken in one clock, but two words are not from the same clock. For a",
        "pair such as `BF_FROM` and `BF_TO`, read twice until both agree. The 16-bit counts",
        "wrap at 65,536.",
        "",
        "## What clears what",
        "",
        "- `clr_counters`: the ring, `stream_ctrl` and message counters.",
        "- `clr_emg`: the EMG counters, and it restarts `seq`.",
        "- `CTRL` bit 1 (register `00`) does both.",
        "- Link, card and sensor counters go to 0 only at reset.",
    ]
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------------------
# The port list of rev1_regs.sv against the table.
# ---------------------------------------------------------------------------
BUS_PORTS = [
    ("clk", "input", 1), ("rst_n", "input", 1), ("ext_wr", "input", 1),
    ("ext_rd", "input", 1), ("ext_addr", "input", 8), ("ext_wdata", "input", 32),
    ("ext_ack", "output", 1), ("ext_rdata", "output", 32),
]

PORT_RE = re.compile(r"^(input|output)\s+(wire|reg)\s*(?:\[\s*(\d+)\s*:\s*0\s*\])?\s*(\w+)$")


def port_faults(path):
    if not path.is_file():
        return [f"{RTL_FILE} is missing"]
    text = re.sub(r"//[^\n]*", "", path.read_text(encoding="utf-8"))
    m = re.search(r"\bmodule\s+rev1_regs\s*\((.*?)\)\s*;", text, re.S)
    if not m:
        return [f"{RTL_FILE}: no port list of module rev1_regs found"]
    got = []
    for item in m.group(1).split(","):
        p = PORT_RE.match(item.strip())
        if not p:
            return [f"{RTL_FILE}: cannot read the port declaration '{item.strip()}'"]
        direction, _, high, name = p.groups()
        got.append((name, direction, int(high) + 1 if high else 1))

    bus_names = {n for n, _, _ in BUS_PORTS}
    bus = [p for p in got if p[0] in bus_names]
    if bus != BUS_PORTS:
        return [f"{RTL_FILE}: the clock, reset and bus ports are not as expected"]
    have = [p for p in got if p[0] not in bus_names]
    want = [(f["name"], "input" if f["kind"] == "ro" else "output", width(f))
            for r in registers() for f in r["fields"]]

    def show(p):
        return f"{p[1]} {p[0]} ({p[2]} bit)" if p else "nothing"

    for i in range(max(len(have), len(want))):
        h = have[i] if i < len(have) else None
        w = want[i] if i < len(want) else None
        if h != w:
            return [f"{RTL_FILE}: port {i + 1} after the bus is {show(h)}, "
                    f"the table has {show(w)}"]
    return []


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true",
                    help="exit 1 if a generated file is stale or the ports differ")
    ap.add_argument("--root", type=pathlib.Path, default=ROOT,
                    help="work on this directory instead of the repository")
    args = ap.parse_args()

    faults = table_faults()
    if faults:
        for f in faults:
            print(f"gen_rev1_regs: bad table: {f}", file=sys.stderr)
        return 2

    files = [(MAP_FILE, gen_map()), (WALK_FILE, gen_walk()), (DOC_FILE, gen_doc())]

    if not args.check:
        for rel, text in files:
            path = args.root / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(text.encode("utf-8"))
            print(f"wrote {rel}")
        return 0

    bad = []
    for rel, text in files:
        path = args.root / rel
        if not path.is_file():
            bad.append(f"{rel} is missing")
        elif path.read_bytes() != text.encode("utf-8"):
            bad.append(f"{rel} is out of date")
    bad += port_faults(args.root / RTL_FILE)
    for b in bad:
        print(f"gen_rev1_regs: {b}", file=sys.stderr)
    if bad:
        print(f"gen_rev1_regs: check failed (regenerate with: python3 {SCRIPT})",
              file=sys.stderr)
        return 1
    print("gen_rev1_regs: generated files and port list are up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
