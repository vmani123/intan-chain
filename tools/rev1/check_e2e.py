#!/usr/bin/env python3
"""Judge the files of the end-to-end bench fpga/sim/tb_rev1_core.sv.

    check_e2e.py check PREFIX   reads PREFIX.ev, PREFIX.xfer and, for the card
                                scenarios, PREFIX.card
    check_e2e.py selftest       damages good made-up data; every damage must be
                                caught by the check it is meant for

PREFIX.xfer is what the ESP model received (format in esp_hd_model.sv and
check_link.py). PREFIX.card is the whole card store, sector 2048 first.
PREFIX.ev is what the bench did and saw, one event per line, ticks in 96 MHz
clocks, register values in hex:

    SCEN n
    RUN tick 0|1          STREAM tick 0|1 hex   (hex: WR_DONE_OFF before it)
    CODEC tick 0|1        KEY n
    MARK tick name        HOLD tick 0|1         (ESP ready held low / let go)
    ACK tick off          RANGE tick from to    TIME tick unix ms
    LINK tick 0|1         SENS imu_n mag_n      CARDSTOP hex
    PERIOD n              (the STATUS_PERIOD written)
    INT tick dev          (a sensor's interrupt line rose; 0 IMU, 1 magnetometer)
    SENSOR_EN tick mask   (only these sensors enabled from here on)
    SECOND n              (ticks per second of the wall clock in this bench)
    REG aa hhhhhhhh       END

The expected EMG samples are computed here from the definition of the pattern
and from the emulator's memory files, never read from the design. Standard
library only; record.py, codec_ref.py and check_link.py do the parsing.
"""

import os
import struct
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import check_link  # noqa: E402
import codec_ref   # noqa: E402
import record      # noqa: E402

MEMDIR = os.path.join(HERE, "..", "..", "fpga", "upstream", "rhd2164-emulator-mem")

N_CH = 128
EMG = (record.RAW16, record.COMPRESSED)
F_REAL, F_CODEC, F_KEY = 1, 2, 4
SECTOR = 512
US = 96.0                       # ticks per microsecond

# Scenarios: 0 raw, 1 codec, 2 outage, 3 loss, 4 card, 5 spill, 6 latency
CARD_SCEN = (4, 5)
STATUS_SCEN = (2, 3, 4, 5)      # STATUS records are asked for


# ----------------------------------------------------------------------------
# inputs
# ----------------------------------------------------------------------------

class Events:
    def __init__(self, text):
        self.lines = [ln.split() for ln in text.splitlines() if ln.strip()]
        self.ended = bool(self.lines) and self.lines[-1] == ["END"]
        self.regs = {int(ln[1], 16): int(ln[2], 16) for ln in self.lines if ln[0] == "REG"}

    def all(self, name):
        return [ln[1:] for ln in self.lines if ln[0] == name]

    def one(self, name):
        found = self.all(name)
        return found[0] if found else None


def diff32(a, b):
    """a - b as a signed 32-bit number."""
    return ((a - b + 0x80000000) & 0xFFFFFFFF) - 0x80000000


def body(rec):
    """The record without the two fields that differ between copies."""
    return rec.raw[:12] + rec.raw[16:-4]


# ----------------------------------------------------------------------------
# expected samples
# ----------------------------------------------------------------------------

def signed(v):
    return v - 0x10000 if v & 0x8000 else v


class Pattern:
    """pattern_gen with realistic set: sample k counted from reset."""

    def __init__(self):
        self.state = [c + 1 for c in range(N_CH)]
        self.done = []

    def sample(self, k):
        while len(self.done) <= k:
            n = len(self.done)
            out = []
            for c in range(N_CH):
                s = self.state[c]
                ph = (n + 8 * (c % 32)) & 255
                tri = ((255 - ph) << 7) - 8192 if ph & 128 else (ph << 7) - 8192
                out.append(signed((tri + (s >> 12) - 8) & 0xFFFF))
                self.state[c] = (s >> 1) ^ (0xB400 if s & 1 else 0)
            self.done.append(out)
        return self.done[k]


def emulator_samples():
    """The 256 samples of the two emulated chips, as they play them."""
    mems = []
    for name in ("chip0_A", "chip0_B", "chip1_A", "chip1_B"):
        with open(os.path.join(MEMDIR, name + ".mem"), encoding="ascii") as handle:
            mems.append([int(w, 16) for ln in handle for w in ln.split("//")[0].split()])
    return [[signed(mems[c // 32][p * 32 + c % 32]) for c in range(N_CH)] for p in range(256)]


# ----------------------------------------------------------------------------
# the check
# ----------------------------------------------------------------------------

def check(ev_text, xfer_buf, card_buf):
    """Returns (faults, report lines). A fault is (check name, message)."""
    faults, report = [], []

    def bad(name, message):
        faults.append((name, message))

    ev = Events(ev_text)
    if not ev.ended:
        bad("ev", "no END line: the bench did not finish")
        return faults, report
    try:
        scen = int(ev.one("SCEN")[0])
        _check(ev, scen, xfer_buf, card_buf, bad, report)
    except (KeyError, IndexError, TypeError, ValueError) as exc:
        bad("ev", "an event or register is missing or malformed: %r" % (exc,))
    return faults, report


def _check(ev, scen, xfer_buf, card_buf, bad, report):
    errors = []
    xfers = [x for x in check_link.read_xfers(xfer_buf, errors) if x is not None]
    arrivals = []                           # (transfer, record) in order of arrival
    for i, x in enumerate(xfers):
        for rec in check_link.split_transfer(x, "transfer %d" % i, errors):
            arrivals.append((x, rec))
    for message in errors:
        bad("whole", message)
    if not arrivals:
        bad("whole", "no record was received")
        return

    stream = {}                             # offset -> first copy
    copies = {}                             # offset -> number of copies
    broken = bool(errors)
    for x, rec in arrivals:
        for code, _, message in record.check(rec.raw, strict=True)[1]:
            bad("whole", "offset %d: %s %s" % (rec.offset, code, message))
            broken = True
        copies[rec.offset] = copies.get(rec.offset, 0) + 1
        if rec.offset not in stream:
            stream[rec.offset] = rec
        elif body(stream[rec.offset]) != body(rec):
            bad("dup", "offset %d: two copies differ" % rec.offset)
    if broken:
        return                              # nothing below could be trusted
    offsets = sorted(stream)
    recs = [stream[o] for o in offsets]
    regs = ev.regs

    # -- complete, loss, start --------------------------------------------
    gaps = []
    for a, b in zip(recs, recs[1:]):
        if a.offset + a.length != b.offset:
            gaps.append((a.offset + a.length, b.offset))
    end = recs[-1].offset + recs[-1].length
    wr_done = regs[0x4C]
    if scen == 3:
        missing = sum(b - a for a, b in gaps) + (wr_done - end)
        if len(gaps) != 1 or missing <= 0:
            bad("loss", "%d gaps, %d bytes missing" % (len(gaps), missing))
        if missing != regs[0x7B]:
            bad("loss", "%d bytes missing, BACKFILL_LOST %d" % (missing, regs[0x7B]))
        if regs[0x4E] != 0:
            bad("loss", "RING_DROPS %d" % regs[0x4E])
        if end != wr_done:
            bad("loss", "the stream ends at %d, WR_DONE_OFF %d" % (end, wr_done))
        report.append("loss: %d bytes missing, BACKFILL_LOST %d" % (missing, regs[0x7B]))
    else:
        if gaps:
            bad("complete", "gaps (from, to): %s" % gaps[:4])
        if end != wr_done:
            bad("complete", "the stream ends at %d, WR_DONE_OFF %d" % (end, wr_done))
    streams = [ln for ln in ev.all("STREAM") if ln[1] == "1"]
    before = int(streams[0][2], 16)
    if recs[0].offset < before:
        bad("start", "first offset %d is from before streaming (%d)" % (recs[0].offset, before))

    # -- seq ---------------------------------------------------------------
    last = {}
    for rec in recs:
        cls = record.seq_class(rec)
        if cls not in last:
            if cls == "EMG" and scen != 3 and rec.seq != 0:
                bad("seq", "the EMG class starts at %d" % rec.seq)
        elif rec.seq != last[cls][0] + 1:
            across_gap = scen == 3 and any(last[cls][1] < a <= rec.offset for a, _ in gaps)
            if not across_gap:
                bad("seq", "%s seq %d after %d at offset %d"
                    % (cls, rec.seq, last[cls][0], rec.offset))
        last[cls] = (rec.seq, rec.offset)

    # -- emg ---------------------------------------------------------------
    emg = [r for r in recs if r.type in EMG]
    if not emg:
        bad("emg", "no EMG record")
        return
    mode = regs[0x03]
    decoder = codec_ref.StreamDecoder()
    pattern = Pattern() if mode & 4 else None
    table = None if mode & 4 else emulator_samples()
    first_pos = None
    decoded = 0
    for rec in emg:
        values = decoder.push(codec_ref.Record(rec.seq, rec.type, rec.flags, rec.payload,
                                               rec.offset, rec.n_ch))
        if values is None:
            # after a loss the coded records up to the next keyframe cannot be read
            if scen != 3:
                bad("emg", "seq %d cannot be decoded" % rec.seq)
                break
            continue
        if pattern is not None:
            want = pattern.sample(rec.seq)
        else:
            if first_pos is None:
                first_pos = next((p for p in range(256) if table[p] == list(values)), None)
                if first_pos is None:
                    bad("emg", "seq %d is no sample of the emulator" % rec.seq)
                    break
                first_seq = rec.seq
            want = table[(first_pos + rec.seq - first_seq) % 256]
        if list(values) != want:
            bad("emg", "seq %d: wrong samples" % rec.seq)
            break
        if (rec.flags & F_REAL) != (mode & F_REAL):
            bad("emg", "seq %d: flag bit 0 is not MODE bit 0" % rec.seq)
            break
        decoded += 1
    seqs = [r.seq for r in emg]
    if scen != 3 and seqs != list(range(seqs[0], regs[0x46])):
        bad("emg", "seq %d to %d, %d records, EMG_SEQ %d"
            % (seqs[0], seqs[-1], len(seqs), regs[0x46]))
    if scen == 3 and seqs[-1] != regs[0x46] - 1:
        bad("emg", "last seq %d, EMG_SEQ %d" % (seqs[-1], regs[0x46]))
    report.append("records: %d received, %d distinct, %d EMG samples right"
                  % (len(arrivals), len(recs), decoded))

    # -- counters ----------------------------------------------------------
    got = sum(r.length for _, r in arrivals)
    if regs[0x57] + regs[0x58] != len(arrivals):
        bad("counters", "RECS_LIVE %d + RECS_BACKFILL %d, %d records received"
            % (regs[0x57], regs[0x58], len(arrivals)))
    if regs[0x5A] != got:
        bad("counters", "BYTES_SENT %d, %d received" % (regs[0x5A], got))
    if regs[0x56] != len(xfers):
        bad("counters", "XFERS_SENT %d, %d transfers" % (regs[0x56], len(xfers)))
    report.append("counters: live %d, backfill %d, live drops %d, backfill lost %d"
                  % (regs[0x57], regs[0x58], regs[0x59], regs[0x7B]))

    # the version-2 registers and the state word, as they stood at the end
    if regs[0x10] != regs[0x46]:
        bad("counters", "FRAMES %d, EMG_SEQ %d" % (regs[0x10], regs[0x46]))
    if regs[0x11] != regs[0x56]:
        bad("counters", "DGRAMS %d, XFERS_SENT %d" % (regs[0x11], regs[0x56]))
    state = regs[0x75]
    if state & 0x0B88 != 0x0B88:            # streaming, ring ready, two chips, tested
        bad("state", "SC_STATE %08x" % state)

    if scen == 1:
        _codec(ev, emg, regs, bad)
    if scen == 2:
        _outage(ev, xfers, regs, bad)
    if scen == 5:
        _resend(ev, stream, copies, regs, bad)
        _link(ev, xfers, bad)
    if scen in CARD_SCEN:
        _card(ev, scen, stream, card_buf, bad, report)
    if scen in STATUS_SCEN:
        _status(ev, scen, recs, gaps, regs, bad)
    if scen == 4:
        _sensors(ev, recs, regs, bad)
    if scen == 5:
        _time(ev, recs, card_buf, bad)
    if scen == 6:
        _latency(ev, arrivals, bad, report)


def _codec(ev, emg, regs, bad):
    """RAW16 while off; COMPRESSED and keyframes while on."""
    key = int(ev.one("KEY")[0])
    switches = [(int(t), int(on)) for t, on in ev.all("CODEC")]
    if [on for _, on in switches] != [1, 0, 1]:
        bad("codec", "the bench did not switch on, off and on: %s" % switches)
        return
    slack = 6000                # the write and one sample: either setting allowed
    keyframes, kinds, run = 0, set(), None
    for rec in emg:
        kinds.add(rec.type)
        if rec.flags & F_KEY:
            keyframes += 1
        near = any(t - slack < rec.t_cap <= t + slack for t, _ in switches)
        on = False
        for t, state in switches:
            if rec.t_cap > t:
                on = bool(state)
        coded = bool(rec.flags & F_CODEC)
        if not near and coded != on:
            bad("codec", "seq %d: codec flag %d, setting %d" % (rec.seq, coded, on))
        if not coded:
            run = None
            if rec.type != record.RAW16 or rec.flags & F_KEY:
                bad("codec", "seq %d: codec off but not plain RAW16" % rec.seq)
            continue
        run = 0 if run is None else run + 1
        is_key = bool(rec.flags & F_KEY)
        if is_key != (run % key == 0):
            bad("codec", "seq %d: keyframe %d at place %d" % (rec.seq, is_key, run))
        if is_key != (rec.type == record.RAW16):
            bad("codec", "seq %d: type %d, keyframe %d" % (rec.seq, rec.type, is_key))
    if kinds != set(EMG):
        bad("codec", "record types seen: %s" % sorted(kinds))
    if keyframes != regs[0x44]:
        bad("codec", "%d keyframes, register 44 says %d" % (keyframes, regs[0x44]))


def _outage(ev, xfers, regs, bad):
    holds = [(int(t), int(low)) for t, low in ev.all("HOLD")]
    if [low for _, low in holds] != [1, 0]:
        bad("outage", "the bench did not hold ready low once")
        return
    low, high = holds[0][0], holds[1][0]
    if high - low < 4000 * US:
        bad("outage", "ready was low for only %.0f us" % ((high - low) / US))
    if regs[0x59] < 20:
        bad("outage", "LIVE_DROPS %d" % regs[0x59])
    if regs[0x58] < regs[0x59]:
        bad("outage", "RECS_BACKFILL %d, LIVE_DROPS %d" % (regs[0x58], regs[0x59]))
    if regs[0x7B] != 0:
        bad("outage", "BACKFILL_LOST %d" % regs[0x7B])
    # STALLS counts while there is something to send and the ESP is not ready:
    # nearly all of the outage, and little else
    if not 0.9 * (high - low) <= regs[0x14] <= 1.25 * (high - low):
        bad("outage", "STALLS %d in an outage of %d ticks" % (regs[0x14], high - low))
    late = [x.t0 for x in xfers if low + 500 < x.t0 < high]
    if late:
        bad("outage", "%d transfers began while ready was held low" % len(late))


def _resend(ev, stream, copies, regs, bad):
    rng = ev.one("RANGE")
    hold = [int(t) for t, low in ev.all("HOLD") if low == "1"]
    if rng is None or not hold:
        bad("resend", "no RANGE or no HOLD")
        return
    lo, hi = int(rng[1]), int(rng[2])
    want = {o for o in stream if lo <= o < hi}
    if not want or lo not in stream:
        bad("resend", "the range [%d, %d) holds no received record" % (lo, hi))
    once = sorted(o for o in want if copies[o] < 2)
    if once:
        bad("resend", "not sent again: %s" % once[:5])
    # copies of records made before the outage come from the RANGE alone
    extra = sorted(o for o in stream
                   if copies[o] > 1 and o not in want and stream[o].t_cap < hold[0] - 50000)
    if extra:
        bad("resend", "sent twice outside the range: %s" % extra[:5])
    if regs[0x58] < len(want):
        bad("resend", "RECS_BACKFILL %d, range of %d records" % (regs[0x58], len(want)))
    if regs[0x7C] >> 16:
        bad("resend", "N_IGNORED %d" % (regs[0x7C] >> 16))


def _link(ev, xfers, bad):
    links = [(int(t), int(up)) for t, up in ev.all("LINK")]
    if [up for _, up in links] != [0, 1]:
        bad("link", "the bench did not send LINK 0 and LINK 1")
        return
    late = [x.t0 for x in xfers if links[0][0] + 500 < x.t0 < links[1][0] - 8000]
    if links[1][0] - links[0][0] < 800 * US:
        bad("link", "the link was down too briefly")
    if late:
        bad("link", "%d transfers began while the link was down" % len(late))


def card_records(card_buf, bad):
    """Header fields and records of the session at the start of the card."""
    head = card_buf[:SECTOR]
    if len(head) < SECTOR:
        bad("card", "no header sector")
        return None, []
    fields = struct.unpack_from("<8s6I", head, 0)
    magic, version, count, s0_off, _, unix_s, sector = fields
    if magic != b"HDEMGSD1" or version != 1 or count != 1 or sector != 2048:
        bad("card", "header %r version %d session %d sector %d" % (magic, version, count, sector))
    if zlib.crc32(head[:508]) != struct.unpack_from("<I", head, 508)[0]:
        bad("card", "header CRC")
    if any(head[32:508]):
        bad("card", "bytes after the header fields are not zero")
    pos, recs = SECTOR, []
    while card_buf[pos:pos + 2] == b"\x5a\xa5":
        try:
            rec = record.parse(card_buf, pos)
        except record.RecordError as exc:
            bad("card", str(exc))
            break
        for code, _, message in record.check(rec.raw, strict=True)[1]:
            bad("card", "offset %d: %s %s" % (rec.offset, code, message))
        if recs and rec.offset < recs[-1].offset + recs[-1].length:
            bad("card", "offset %d does not rise" % rec.offset)
        recs.append(rec)
        pos += rec.length
    fill = -(-pos // SECTOR) * SECTOR
    if any(card_buf[pos:fill]):
        bad("card", "the rest of the last sector is not zero")
    if any(card_buf[fill:]):
        bad("card", "something was written after the session")
    return (s0_off, unix_s, fill), recs


def _card(ev, scen, stream, card_buf, bad, report):
    head, recs = card_records(card_buf or b"", bad)
    name = "card_all" if scen == 4 else "card_spill"
    if head is None or not recs:
        bad(name, "no record on the card")
        return
    s0_off = head[0]
    for rec in recs:
        got = stream.get(rec.offset)
        if got is not None and body(got) != body(rec):
            bad("card", "offset %d differs from the copy sent over the link" % rec.offset)
    if recs[0].offset != s0_off:
        bad(name, "first offset %d, s0_off %d" % (recs[0].offset, s0_off))
    gaps = [b.offset for a, b in zip(recs, recs[1:]) if a.offset + a.length != b.offset]
    if gaps:
        bad(name, "gaps before offsets %s" % gaps[:4])
    end = recs[-1].offset + recs[-1].length
    if scen == 4:
        stop = int(ev.one("CARDSTOP")[0], 16)
        if end != stop:
            bad(name, "the card ends at %d, streaming stopped at %d" % (end, stop))
        regs = ev.regs                      # read once the session had closed
        if regs[0x51] != stop:
            bad(name, "RDB_CUR %d, streaming stopped at %d" % (regs[0x51], stop))
        if regs[0x52] != 0:
            bad(name, "RDB_LOST %d" % regs[0x52])
        sectors = head[2] // SECTOR         # the header sector included
        if regs[0x63] != sectors or regs[0x62] != 2048 + sectors:
            bad(name, "SD_WRITTEN %d, next sector %d; the card holds %d sectors"
                % (regs[0x63], regs[0x62], sectors))
        if not regs[0x61] & 4 or not regs[0x64]:
            bad(name, "SD_STAT %08x, SD_MAX_BUSY %d" % (regs[0x61], regs[0x64]))
    else:
        ack = int(ev.one("ACK")[1])
        if ack == 0:
            bad(name, "the ACK offset is 0, which an ignored ACK would give too")
        if s0_off != ack:
            bad(name, "session starts at %d, ACK was %d" % (s0_off, ack))
        back = [int(t) for t, low in ev.all("HOLD") if low == "0"][0]
        need = [o for o, r in stream.items() if o >= ack and r.t_cap < back]
        have = {r.offset for r in recs}
        lost = sorted(o for o in need if o not in have)
        if not need or lost:
            bad(name, "%d records from the ACK to the end of the outage, missing %s"
                % (len(need), lost[:5]))
    report.append("card: %d records, offsets %d to %d" % (len(recs), recs[0].offset, end))


def _status(ev, scen, recs, gaps, regs, bad):
    """The eight words of every STATUS record: ack_off, oldest_off, live_drops,
    ring_drops, backfill_lost, sd_sector, state, emg_overruns."""
    st = [r for r in recs if r.type == record.STATUS]
    if len(st) < 4:
        bad("status", "%d STATUS records" % len(st))
        return
    period = int(ev.one("PERIOD")[0])
    fields = [struct.unpack("<8I", r.payload) for r in st]
    for a, b in zip(st, st[1:]):
        step = diff32(b.t_cap, a.t_cap)
        n = max(1, (step + period // 2) // period)
        lost = scen == 3 and any(a.offset < g <= b.offset for g, _ in gaps)
        if abs(step - n * period) > 10000 or (n != 1 and not lost):
            bad("status", "t_cap steps by %d, period %d" % (step, period))
            break
    for name, at, reg in (("oldest_off", 1, 0x4D), ("live_drops", 2, 0x59),
                          ("ring_drops", 3, 0x4E), ("backfill_lost", 4, 0x7B),
                          ("sd_sector", 5, 0x62)):
        values = [f[at] for f in fields]
        if values != sorted(values) or values[-1] > regs[reg]:
            bad("status", "%s falls or passes its register: %s" % (name, values))
    if any(f[7] != regs[0x43] for f in fields):
        bad("status", "emg_overruns is not register 43 (%d)" % regs[0x43])
    if scen in CARD_SCEN and fields[-1][5] <= 2048:
        bad("status", "sd_sector never passed the first sector: %d" % fields[-1][5])
    if scen not in CARD_SCEN and fields[0][5] != regs[0x62]:
        bad("status", "sd_sector %d without a card, register %d" % (fields[0][5], regs[0x62]))

    # the state word: streaming, ring ready with two chips, the card mode
    holds = [int(t) for t, _ in ev.all("HOLD")]
    mode = {2: 0, 3: 0, 4: 1, 5: 2}[scen]
    for rec, f in zip(st, fields):
        state = f[6]
        if state & 0x0388 != 0x0388:
            bad("status", "state %08x: not streaming with a ready ring" % state)
            break
        # scenario 5 changes the mode after its outage
        if (scen != 5 or (len(holds) == 2 and rec.t_cap < holds[1])) and (state >> 14) & 3 != mode:
            bad("status", "state %08x: card mode is not %d" % (state, mode))
            break
    if scen in CARD_SCEN and not any(f[6] & (1 << 21) for f in fields):
        bad("status", "no record was made with a card session open")

    if scen in (2, 3):
        if len(holds) != 2:
            bad("status", "the bench did not hold ready low once")
            return
        inside = [f for r, f in zip(st, fields) if holds[0] + 1000 < r.t_cap < holds[1]]
        if not inside or any(f[6] & 2 for f in inside) or not any(f[6] & 2 for f in fields):
            bad("status", "state does not follow the ready line through the outage")
        last = fields[-1]
        if st[-1].t_cap < holds[1]:
            bad("status", "no STATUS record after the outage")
        for name, at, reg in (("live_drops", 2, 0x59), ("ring_drops", 3, 0x4E),
                              ("backfill_lost", 4, 0x7B)):
            if last[at] != regs[reg]:
                bad("status", "the last record says %s %d, the register %d"
                    % (name, last[at], regs[reg]))
        # oldest_off goes on moving with the stream, by less than 8 kB here
        if not (last[1] > 0 and 0 <= diff32(regs[0x4D], last[1]) <= 8192):
            bad("status", "the last record says oldest_off %d, the register %d"
                % (last[1], regs[0x4D]))
        return

    ack = ev.one("ACK")
    for rec, f in zip(st, fields):
        if ack is None or rec.t_cap < int(ack[0]) - 10000:
            want = 0
        elif rec.t_cap > int(ack[0]) + 1000:
            want = int(ack[1])
        else:
            continue
        if f[0] != want:
            bad("status", "ack_off %d, expected %d" % (f[0], want))
            break
    if ack is not None and (fields[-1][0] != int(ack[1]) or regs[0x76] != int(ack[1])):
        bad("status", "the ACK is not shown: record %d, register %d"
            % (fields[-1][0], regs[0x76]))


def _sensors(ev, recs, regs, bad):
    imu_n, mag_n = (int(v) for v in ev.one("SENS"))
    if regs[0x6B] & 0x0700FFFF != 0x07003047:
        bad("sensors", "SENS_STAT %08x: identities or set-up" % regs[0x6B])
    switches = [(int(t), int(mask)) for t, mask in ev.all("SENSOR_EN")]
    if [m for _, m in switches] != [1, 2]:
        bad("sensors", "the bench did not run one sensor at a time: %s" % switches)
        return
    ends = [t for t, _ in switches[1:]] + [1 << 32]
    for dev, length, mul_n, mul_k, base, mask6, count_reg, served in (
            (0, 14, 13, 19, 0x40, 0xFF, 0x6C, imu_n),
            (1, 7, 11, 37, 0xC1, 0xFC, 0x6D, mag_n)):
        got = [r for r in recs if r.type == record.SENSOR and r.n_ch == dev]
        if len(got) < 10:
            bad("sensors", "device %d: %d records" % (dev, len(got)))
            continue
        # t_cap is the tick at which this reading's interrupt edge came through
        # the pad flip-flop and the synchroniser: a few clocks after the edge
        edges = [int(t) for t, d in ev.all("INT") if int(d) == dev]
        at = 0
        for i, rec in enumerate(got):
            while at < len(edges) and edges[at] < rec.t_cap - 8:
                at += 1
            if at == len(edges) or edges[at] > rec.t_cap:
                bad("sensors", "device %d record %d: t_cap %d is at no interrupt edge"
                    % (dev, i, rec.t_cap))
                break
            at += 1                         # one edge, one record
        for (start, mask), stop in zip(switches, ends):
            count = sum(1 for r in got if start < r.t_cap < stop)
            if mask >> dev & 1 and count < 2:
                bad("sensors", "device %d alone: %d records" % (dev, count))
            if not mask >> dev & 1 and count:
                bad("sensors", "device %d disabled: %d records" % (dev, count))
        inverse = pow(mul_n, -1, 256)
        prev = None
        for i, rec in enumerate(got):
            n = ((rec.payload[0] - base) * inverse) & 255
            want = [(n * mul_n + k * mul_k + base) & 255 for k in range(length)]
            if length > 6:
                want[6] &= mask6
            if bytes(want) != rec.payload:
                bad("sensors", "device %d record %d: wrong bytes" % (dev, i))
                break
            if prev is not None and n != (prev[0] + 1) & 255:
                # samples are skipped only while the device was off
                if not any(prev[1] < t <= rec.t_cap for t, _ in switches):
                    bad("sensors", "device %d: sample %d follows %d" % (dev, n, prev[0]))
                    break
            prev = (n, rec.t_cap)
        if len(got) != regs[count_reg] or len(got) != served:
            bad("sensors", "device %d: %d records, counter %d, the model served %d"
                % (dev, len(got), regs[count_reg], served))


def _time(ev, recs, card_buf, bad):
    sent = ev.one("TIME")
    times = [r for r in recs if r.type == record.TIME]
    if sent is None or len(times) != 1:
        bad("time", "%d TIME records" % len(times))
        return
    tick, unix_s, ms = (int(v) for v in sent)
    rec = times[0]
    got_unix, got_ms, zero, emg_seq = struct.unpack("<IHHI", rec.payload)
    if (got_unix, got_ms, zero) != (unix_s, ms, 0):
        bad("time", "TIME says %d.%03d, sent %d.%03d" % (got_unix, got_ms, unix_s, ms))
    if not 0 <= diff32(tick, rec.t_cap) <= 200 * US:
        bad("time", "t_cap is %d ticks before the event" % diff32(tick, rec.t_cap))
    earlier = sum(1 for r in recs if r.type in EMG and r.t_cap < rec.t_cap)
    if abs(emg_seq - earlier) > 1:
        bad("time", "emg_seq %d, %d EMG records before it" % (emg_seq, earlier))
    if card_buf and len(card_buf) >= SECTOR:
        # the header's second, from its own tick: the bench's seconds are short
        head_tick, card_unix = struct.unpack_from("<II", card_buf, 20)
        second = int(ev.one("SECOND")[0])
        want = unix_s + (diff32(head_tick, rec.t_cap) + ms * (second // 1000)) // second
        if abs(card_unix - want) > 1:
            bad("time", "the card header says second %d, expected %d" % (card_unix, want))


def _latency(ev, arrivals, bad, report):
    marks = [(int(t), name) for t, name in ev.all("MARK")]
    if [n for _, n in marks] != ["raw1", "coded1", "raw5", "coded5"]:
        bad("latency", "phases: %s" % [n for _, n in marks])
        return
    live, top = [], -1
    for x, rec in arrivals:
        if rec.offset > top:
            top = rec.offset
            if rec.type in EMG:
                live.append((x, rec))
    period = 48000                  # ticks, as the bench sets it
    for i, (start, name) in enumerate(marks):
        stop = marks[i + 1][0] if i + 1 < len(marks) else 1 << 32
        group = [(x, r) for x, r in live if start <= r.t_cap < stop]
        recs = 5 if name.endswith("5") else 1
        if len(group) < 8:
            bad("latency", "%s: only %d records" % (name, len(group)))
            continue
        limit = (recs - 1) * period + 1000 * US
        line = "latency %-6s %2d records" % (name, len(group))
        for what, values in (("t_tx - t_cap", [diff32(r.t_tx, r.t_cap) for _, r in group]),
                             ("end of transfer - t_cap",
                              [diff32(x.t1, r.t_cap) for x, r in group])):
            values.sort()
            if values[0] < 0 or values[-1] > limit:
                bad("latency", "%s: %s from %d to %d ticks" % (name, what, values[0], values[-1]))
            line += "; %s min/median/max %.1f / %.1f / %.1f us" % (
                what, values[0] / US, values[len(values) // 2] / US, values[-1] / US)
        report.append(line)


# ----------------------------------------------------------------------------
# selftest
# ----------------------------------------------------------------------------

def make(scen, damage=None):
    """Made-up good files for one scenario, or with one damage."""
    pattern = Pattern()
    enc = codec_ref.StreamEncoder(key_interval=4, codec_on=False)
    seqs, offset, t = dict.fromkeys(record.CLASSES, 0), 0, 100000
    recs, ev = [], ["SCEN %d" % scen, "STREAM 90000 1 00000000", "KEY 4", "PERIOD 48000",
                "SECOND 96000000"]
    counts = [0, 0]

    def add(rtype, payload, t_cap, n_ch=0, flags=0):
        nonlocal offset
        cls = ("EMG" if rtype in EMG else "SENSOR%d" % n_ch if rtype == record.SENSOR
               else "TIME" if rtype == record.TIME else "STATUS")
        raw = record.build(rtype, payload, seq=seqs[cls], t_cap=t_cap, n_ch=n_ch,
                           offset=offset, flags=flags, t_tx=t_cap + 1200)
        seqs[cls] += 1
        offset += len(raw)
        recs.append(raw)
        return raw

    ack_off = 0
    n_emg = 24
    status_at = 0
    drops = 30 if scen == 2 else 3
    mode = {4: 1, 5: 2}.get(scen, 0)
    if scen in (2, 3):
        ev += ["HOLD 500000 1", "HOLD 900000 0"]
    enabled = 3
    for k in range(n_emg):
        t = 100000 + 48000 * k
        if scen == 4 and k in (12, 18):
            enabled = 1 if k == 12 else 2
            ev.append("SENSOR_EN %d %d" % (t - 100, enabled))
        if scen == 1 and k in (6, 14, 18):
            on = k != 14
            enc.set_codec(on)
            ev.append("CODEC %d %d" % (t - 20000, on))
        if scen == 5 and k == 8:
            ack_off = offset
            ev.append("ACK %d %d" % (t - 100, ack_off))
            add(record.TIME, struct.pack("<IHHI", 1000, 5, 0, k), t - 5000)
            ev.append("TIME %d 1000 5" % (t - 4000))
        values = pattern.sample(k)
        coded = enc.encode(values)
        add(coded.type, coded.payload, t, n_ch=N_CH, flags=coded.flags | F_REAL)
        if scen == 4:
            for dev, length, mul_n, mul_k, base in ((0, 14, 13, 19, 0x40), (1, 7, 11, 37, 0xC1)):
                if not enabled >> dev & 1 and not (damage == "disabled sensor" and k == 20):
                    continue
                n = counts[dev] + 1
                counts[dev] = n
                data = [(n * mul_n + j * mul_k + base) & 255 for j in range(length)]
                if length > 6:
                    data[6] &= 0xFC if dev else 0xFF
                if damage == "sensor repeated" and dev == 0 and n == 7:
                    data = [((n - 1) * mul_n + j * mul_k + base) & 255 for j in range(length)]
                t_cap = t + 10 + dev
                ev.append("INT %d %d" % (t_cap - 3, dev))
                if damage == "sensor time" and dev == 1 and n == 5:
                    t_cap += 40
                add(record.SENSOR, bytes(data), t_cap, n_ch=dev)
        if scen in STATUS_SCEN and k % 4 == 0:
            t_st = 100100 + 48000 * 4 * status_at
            live = drops if status_at else 0
            if damage == "status falls" and status_at == 3:
                live = 1
            sector = 2048 + (status_at + 1 if scen in CARD_SCEN else 0)
            state = 0x0388 | mode << 14 | (1 << 21 if scen in CARD_SCEN else 0)
            state |= 0 if scen in (2, 3) and 500000 < t_st < 900000 else 2
            over = 5 if damage == "status overruns" else 0
            if damage == "status sector":
                sector = 0
            add(record.STATUS, struct.pack("<8I", ack_off, 50, live, 0, 0, sector,
                                           state, over), t_st)
            status_at += 1
    ev[3] = "PERIOD %d" % (48000 * 4)

    lost = 0
    keep = list(recs)
    if scen == 3:
        lost = sum(len(r) for r in keep[5:8])
        del keep[5:8]
        for i, r in enumerate(keep):        # after the outage STATUS reports the loss
            p = record.parse(r)
            if p.type == record.STATUS and p.t_cap > 900000:
                keep[i] = record._patched(r, 24 + 16, struct.pack("<I", lost))

    # transfers, then the damages that act on them
    arrive = list(keep)
    lo = hi = 0
    if scen == 5:
        parsed = [record.parse(r) for r in recs]
        lo, hi = parsed[8].offset, parsed[12].offset
        arrive += [r for r in keep if lo <= record.parse(r).offset < hi]
        ev.append("RANGE %d %d %d" % (600000, lo, hi))
        ev += ["HOLD %d 1" % (100000 + 48000 * 16), "HOLD %d 0" % (100000 + 48000 * 21),
               "LINK %d 0" % 3000000, "LINK %d 1" % 3100000]
    if damage == "payload bit":
        arrive[3] = arrive[3][:40] + bytes([arrive[3][40] ^ 4]) + arrive[3][41:]
    if damage == "payload bit, CRC right":
        r = arrive[3][:40] + bytes([arrive[3][40] ^ 4]) + arrive[3][41:-4]
        arrive[3] = r + struct.pack("<I", record.crc(r))
    if damage == "record removed":
        del arrive[4]
    if damage == "seq swapped":
        a, b = arrive[3], arrive[4]
        arrive[3] = record._patched(a, 4, b[4:8])
        arrive[4] = record._patched(b, 4, a[4:8])
    if damage == "duplicate differs":
        arrive.append(record._patched(arrive[2], 30, bytes([arrive[2][30] ^ 1])))
    if damage == "coded in the wrong place":
        r = record.parse(arrive[2])
        arrive[2] = record.build(record.COMPRESSED, r.payload[:100], seq=r.seq, t_cap=r.t_cap,
                                 n_ch=N_CH, offset=r.offset, flags=F_REAL | F_CODEC)
    if damage == "TIME off by one":
        for i, r in enumerate(arrive):
            if r[2] == record.TIME:
                arrive[i] = record._patched(r, 24, struct.pack("<I", 1001))

    xfer, n_bytes, n_x = b"", 0, 0
    per = 1 if scen == 6 else 3
    for i in range(0, len(arrive), per):
        data = b"".join(arrive[i:i + per])
        last = record.parse(arrive[min(i + per, len(arrive)) - 1])
        t0 = last.t_cap + 1000
        if scen == 2 and 500000 < t0 < 900000:  # nothing begins while ready is held low
            t0 = 900010
        xfer += struct.pack("<6I", len(data), t0, t0 + 8000, 1, 0, 0) + data
        n_bytes += len(data)
        n_x += 1
    if damage == "empty xfer":
        xfer = b""

    end = offset
    regs = {0x03: 5, 0x46: n_emg, 0x4C: end, 0x4D: 100, 0x4E: 0,
            0x10: n_emg, 0x11: n_x, 0x14: 400000, 0x43: 0,
            0x51: end, 0x52: 0, 0x61: 0x17, 0x64: 500, 0x6B: 0x07003047,
            0x75: 0x0B8B, 0x76: ack_off,
            0x44: sum(1 for r in keep if r[2] == record.RAW16 and r[3] & F_KEY),
            0x56: n_x, 0x57: len(keep), 0x58: len(arrive) - len(keep), 0x59: 3,
            0x5A: n_bytes, 0x7B: lost, 0x7C: 0, 0x6C: counts[0], 0x6D: counts[1]}
    if scen == 2:                           # more records backfilled than dropped
        regs.update({0x57: len(arrive) - 30, 0x58: 30, 0x59: 30})
    if damage == "DGRAMS off":
        regs[0x11] += 1
    if damage == "STALLS short":
        regs[0x14] = 1000
    if scen == 3 and damage == "BACKFILL_LOST off by 4":
        regs[0x7B] += 4
    ev.append("SENS %d %d" % (counts[0], counts[1]))
    ev.append("CARDSTOP %08x" % end)

    card = None
    if scen in CARD_SCEN:
        s0 = ack_off if scen == 5 else 0
        stored = [r[:12] + bytes(4) + r[16:] for r in recs if record.parse(r).offset >= s0]
        if damage == "card record removed":
            del stored[5]
        # header tick a little after the TIME record's t_cap (100000 + 48000 * 8 - 5000)
        head = struct.pack("<8s6I", b"HDEMGSD1", 1, 1, s0, 480000, 1000 if scen == 5 else 0, 2048)
        head += bytes(508 - len(head))
        head += struct.pack("<I", zlib.crc32(head))
        data = b"".join(stored)
        if damage == "card byte flipped":
            data = data[:100] + bytes([data[100] ^ 2]) + data[101:]
        if damage == "card tail cut":
            data = data[:-600]
        card = head + data + bytes(-len(data) % SECTOR) + bytes(SECTOR * 2)
    sectors = 0 if card is None else len(card) // SECTOR - 2
    regs.update({0x62: 2048 + (sectors if scen == 4 else 20 if scen == 5 else 0),
                 0x63: sectors})

    for addr, value in regs.items():
        ev.append("REG %02x %08x" % (addr, value))
    ev.append("END")
    if damage == "no END":
        ev.pop()
    return "\n".join(ev) + "\n", xfer, card


def selftest():
    failures, cases = [], 0
    for scen in (1, 2, 3, 4, 5):
        cases += 1
        faults, _ = check(*make(scen))
        ok = not faults
        print("  %s  good data, scenario %d  %s" % ("pass" if ok else "FAIL", scen,
                                                   "" if ok else faults[:4]))
        if not ok:
            failures.append("good %d" % scen)
    for damage, scen, name in (
            ("payload bit", 1, "whole"),
            ("payload bit, CRC right", 1, "emg"),
            ("record removed", 1, "complete"),
            ("seq swapped", 1, "seq"),
            ("duplicate differs", 1, "dup"),
            ("coded in the wrong place", 1, "codec"),
            ("BACKFILL_LOST off by 4", 3, "loss"),
            ("card record removed", 4, "card_all"),
            ("card byte flipped", 4, "card"),
            ("card tail cut", 4, "card_all"),
            ("card record removed", 5, "card_spill"),
            ("sensor repeated", 4, "sensors"),
            ("TIME off by one", 5, "time"),
            ("status falls", 5, "status"),
            ("status falls", 2, "status"),
            ("status overruns", 4, "status"),
            ("status sector", 5, "status"),
            ("sensor time", 4, "sensors"),
            ("disabled sensor", 4, "sensors"),
            ("DGRAMS off", 1, "counters"),
            ("STALLS short", 2, "outage"),
            ("no END", 1, "ev"),
            ("empty xfer", 1, "whole")):
        cases += 1
        names = {n for n, _ in check(*make(scen, damage))[0]}
        ok = name in names
        print("  %s  %s -> %s  (%s)" % ("pass" if ok else "FAIL", damage, name,
                                        ",".join(sorted(names)) or "no fault"))
        if not ok:
            failures.append(damage)
    if failures:
        print("SELFTEST FAILED: %d of %d cases" % (len(failures), cases))
        return 1
    print("SELFTEST PASSED (%d cases)" % cases)
    return 0


# ----------------------------------------------------------------------------
# command
# ----------------------------------------------------------------------------

def main(argv):
    if argv[:1] == ["selftest"] and len(argv) == 1:
        return selftest()
    if argv[:1] != ["check"] or len(argv) != 2:
        print(__doc__)
        return 2
    prefix = argv[1]
    try:
        with open(prefix + ".ev", encoding="ascii") as handle:
            ev_text = handle.read()
        with open(prefix + ".xfer", "rb") as handle:
            xfer_buf = handle.read()
        card_buf = None
        scen = Events(ev_text).one("SCEN")
        if scen is not None and int(scen[0]) in CARD_SCEN:
            with open(prefix + ".card", "rb") as handle:
                card_buf = handle.read()
    except OSError as exc:
        print("check_e2e: %s" % exc)
        return 1
    faults, report = check(ev_text, xfer_buf, card_buf)
    for line in report:
        print(line)
    for name, message in faults[:20]:
        print("FAULT %-10s %s" % (name, message))
    if faults:
        print("check_e2e: %d fault(s) in %s" % (len(faults), prefix))
        return 1
    print("check_e2e: %s is good" % prefix)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
