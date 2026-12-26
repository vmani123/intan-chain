#!/usr/bin/env python3
"""Judge the files a PSRAM ring testbench writes. Standard library only.

    check_ring.py PREFIX...     check PREFIX.in, PREFIX.a, PREFIX.b and PREFIX.ev
    check_ring.py selftest      damage a small made-up set, expect each caught

PREFIX.in is every byte pushed into the ring, PREFIX.a and PREFIX.b every byte
the two readers gave out, PREFIX.ev the events (docs/rev1/briefs/M4.md 5.1;
CFG carries a fifth number, the bytes in .in at that moment, and CLEAR marks a
counter clear). Exit 0 only if every prefix passes.

The point of the checks: what a reader gives out is whole records exactly as
pushed, and every byte of its range is either given out or reported as skipped,
and each skip has a reason and lands on a record.
"""

import bisect
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import record  # noqa: E402

M32 = 0xFFFFFFFF
LONGEST = 284
SEARCH_SLACK = 64       # bytes the writer may be granted while a reader searches


def sdiff(a, b):
    """a - b as a signed 32-bit number: negative means a is before b."""
    d = (a - b) & M32
    return d - (1 << 32) if d & 0x80000000 else d


class Session:
    def __init__(self, start, off0):
        self.start = start          # first byte in .in
        self.end = None
        self.off0 = off0
        self.cfg_pos = []           # .in position of each CFG
        self.drops = {}             # offset -> length
        self.records = []           # (position in .in, Record)
        self.fills = {}

    def fill_of(self, pos):
        return bisect.bisect_right(self.cfg_pos, pos) - 1

    def fill(self, n):
        """(accepted records by offset, their offsets from off0 sorted, ends)"""
        if n not in self.fills:
            by_off = {}
            for pos, rec in self.records:
                if self.fill_of(pos) == n and rec.offset not in self.drops:
                    by_off[rec.offset] = rec
            rel = sorted((o - self.off0) & M32 for o in by_off)
            ends = {(o + r.length) & M32 for o, r in by_off.items()}
            self.fills[n] = (by_off, rel, ends)
        return self.fills[n]


class Read:
    def __init__(self, begin, end, follow, count, fill, bad):
        self.begin, self.to, self.follow, self.count = begin, end, follow, count
        self.fill = fill
        self.bad = bad              # offsets damaged before this read began
        self.skips = []


def sessions_of(data, lines, errors):
    sessions = []
    for words in lines:
        if words[0] == "RESET":
            pos = int(words[1], 16)
            if sessions:
                sessions[-1].end = pos
            sessions.append(Session(pos, int(words[2], 16)))
        elif not sessions:
            errors.append("%s before the first RESET" % words[0])
            return []
        elif words[0] == "CFG":
            sessions[-1].cfg_pos.append(int(words[5], 16))
        elif words[0] == "DROP":
            sessions[-1].drops[int(words[1], 16)] = int(words[2], 16)
    if sessions:
        sessions[-1].end = len(data)

    for n, s in enumerate(sessions):
        chunk = data[s.start:s.end]
        if not chunk:
            continue
        records, faults = record.check(chunk, first_offset=s.off0, first_seq=0, t_tx_zero=True)
        errors.extend("session %d, .in: %s" % (n, f[2]) for f in faults[:5])
        s.records = [(s.start + r.pos, r) for r in records]
        pushed = {r.offset: r for r in records}
        for off, length in s.drops.items():
            if off not in pushed or pushed[off].length != length:
                errors.append("session %d: DROP %X %X is no pushed record" % (n, off, length))
        for pos, r in s.records:
            if s.fill_of(pos) < 0 and r.offset not in s.drops:
                errors.append("session %d: record %X taken before the ring was ready"
                              % (n, r.offset))
                break
    return sessions


def check_skip(session, read, skip, cfg, errors, who):
    begin, to, head, done = skip
    size, guard, shift = cfg
    by_off, rel, ends = session.fill(read.fill)
    name = "%s: skip %X to %X" % (who, begin, to)

    if sdiff(to, begin) <= 0:
        errors.append(name + " does not move forward")
    if not rel:
        errors.append(name + " with no record in the ring")
        return

    first = (session.off0 + rel[0]) & M32
    dropped_or_bad = begin in session.drops or begin in read.bad
    if not (sdiff(begin, first) < 0 or dropped_or_bad or begin not in by_off
            or ((head - begin) & M32) > size - guard):
        errors.append(name + " has no reason")

    from_bad = begin in read.bad
    lands = to in by_off or to in ends or (not read.follow and to == read.to)
    if not lands and not (from_bad and 0 < sdiff(to, begin) <= LONGEST):
        errors.append(name + " does not land on a record")

    # An overtaken reader lands 2*guard away from the writer. A jump to the
    # first record or to the end of the range is not a search. A hole granted
    # during the search moves head by the hole's length.
    clamped = not read.follow and to == read.to
    if ((head - begin) & M32) > size - guard and not (from_bad or clamped or to == first):
        hole = sum(n for off, n in session.drops.items()
                   if sdiff(off, to) >= 0 and sdiff(head, off) > 0)
        if sdiff(head, to) - hole > size - 2 * guard + SEARCH_SLACK:
            errors.append(name + " lands too close to the writer")

    if not from_bad and ((head - begin) & M32) <= size - 2 * guard:
        block_end = (((begin >> shift) + 1) << shift) & M32
        i = bisect.bisect_left(rel, (block_end - session.off0) & M32)
        if i < len(rel):
            later = (session.off0 + rel[i]) & M32
            if sdiff(later, done) < 0 and sdiff(to, later) > 0:
                errors.append(name + " passes the record at %X in a later block" % later)


def check_read(session, read, data, cur, cfg, errors, who):
    by_off = session.fill(read.fill)[0]
    out, pos = [], 0
    while pos < len(data):
        try:
            rec = record.parse(data, pos)
        except record.RecordError as exc:
            errors.append("%s: output %s" % (who, exc))
            break
        if not rec.crc_ok:
            errors.append("%s: record %X given out with a bad CRC" % (who, rec.offset))
        want = by_off.get(rec.offset)
        if want is None:
            errors.append("%s: record %X given out is not one the ring took" % (who, rec.offset))
        elif want.raw != rec.raw:
            errors.append("%s: record %X differs from what was pushed" % (who, rec.offset))
        if rec.offset in read.bad:
            errors.append("%s: damaged record %X given out" % (who, rec.offset))
        out.append(rec)
        pos += rec.length

    at, i, j = read.begin, 0, 0
    while True:
        if j < len(read.skips) and read.skips[j][0] == at:
            check_skip(session, read, read.skips[j], cfg, errors, who)
            at = read.skips[j][1]
            j += 1
        elif i < len(out) and out[i].offset == at:
            at = (at + out[i].length) & M32
            i += 1
        else:
            break
    if i != len(out) or j != len(read.skips):
        errors.append("%s: at %X neither a record nor a skip follows (%d of %d records, "
                      "%d of %d skips walked)" % (who, at, i, len(out), j, len(read.skips)))
    elif at != cur:
        errors.append("%s: accounted up to %X, cur_off is %X" % (who, at, cur))


def check(data, ev_text, out_a, out_b):
    """Returns (errors, counts)."""
    errors = []
    counts = {"pushed": 0, "dropped": 0, "out": 0, "skips": 0, "reads": 0}
    lines = [s.split() for s in ev_text.splitlines() if s.strip()]
    sessions = sessions_of(data, lines, errors)
    if not sessions:
        errors.append("no session")
        return errors, counts
    counts["pushed"] = sum(len(s.records) for s in sessions)
    counts["dropped"] = sum(len(s.drops) for s in sessions)

    out = {"a": out_a, "b": out_b}
    used = {"a": 0, "b": 0}
    n, session, cfg, fill = -1, None, None, -1
    reads, lost, bad, drops, ended = {}, {"a": 0, "b": 0}, set(), 0, False
    for num, words in enumerate(lines, 1):
        kind = words[0]
        where = "ev line %d" % num
        if ended:
            errors.append(where + ": event after END")
            break
        if kind == "RESET":
            if reads:
                errors.append(where + ": reset while a reader is busy")
            n += 1
            session, cfg, fill = sessions[n], None, -1
            reads, lost, bad, drops = {}, {"a": 0, "b": 0}, set(), 0
        elif kind == "CFG":
            cfg = (int(words[1], 16), int(words[2], 16), int(words[3]))
            fill += 1
        elif kind == "DROP":
            drops += 1
        elif kind == "BAD":
            bad.add(int(words[1], 16))
        elif kind == "CLEAR":
            lost, drops = {"a": 0, "b": 0}, 0
        elif kind == "START":
            who = words[1]
            if who in reads:
                errors.append(where + ": START while busy")
            reads[who] = Read(int(words[2], 16), int(words[3], 16), int(words[4], 16),
                              int(words[5], 16), fill, frozenset(bad))
        elif kind == "SKIP":
            who = words[1]
            skip = tuple(int(w, 16) for w in words[2:6])
            if who not in reads:
                errors.append(where + ": SKIP while idle")
                continue
            # a read started before the ring was ready belongs to the filling
            # that it first meets
            if reads[who].fill < 0:
                reads[who].fill = fill
            reads[who].skips.append(skip)
            lost[who] = (lost[who] + skip[1] - skip[0]) & M32
            counts["skips"] += 1
        elif kind == "DONE":
            who = words[1]
            cur, total, count = (int(w, 16) for w in words[2:5])
            read = reads.pop(who, None)
            if read is None:
                errors.append(where + ": DONE without START")
                continue
            if read.fill < 0:
                read.fill = fill
            if total != lost[who]:
                errors.append("%s: reader %s counts %X lost, the skips add to %X"
                              % (where, who, total, lost[who]))
            piece = out[who][read.count:count]
            used[who] = count
            counts["reads"] += 1
            before = len(errors)
            if cfg is None:
                if piece or read.skips:
                    errors.append(where + ": output before the ring was ready")
            else:
                check_read(session, read, piece, cur, cfg, errors,
                           "%s reader %s" % (where, who))
            counts["out"] += sum(1 for _ in _whole(piece)) if len(errors) == before else 0
        elif kind == "END":
            ended = True
            ring_drops, done_off = int(words[1], 16), int(words[2], 16)
            if ring_drops != drops:
                errors.append("END: ring_drops %d, %d DROP lines" % (ring_drops, drops))
            want = 0
            for pos, r in reversed(session.records):
                if r.offset not in session.drops:
                    want = (r.offset + r.length) & M32
                    break
            if done_off != want:
                errors.append("END: wr_done_off %X, last record taken ends at %X"
                              % (done_off, want))
        else:
            errors.append(where + ": unknown event " + kind)
        if len(errors) > 40:
            break

    if not ended:
        errors.append("no END")
    if reads:
        errors.append("a reader is still busy at the end")
    for who in "ab":
        if ended and used[who] != len(out[who]):
            errors.append("reader %s: %d bytes in the file, %d inside reads"
                          % (who, len(out[who]), used[who]))
    return errors, counts


def _whole(data):
    try:
        yield from record.iter_records(data)
    except record.RecordError:
        return


# ----------------------------------------------------------------------------
# selftest
# ----------------------------------------------------------------------------

class _Made:
    """A small set as a good ring would write it: 4096 bytes, guard 128,
    blocks of 512. Record 5 is dropped; record 14 is damaged in the ring."""

    def __init__(self):
        self.recs, off = [], 0
        for i in range(30):
            payload = bytes((i * 31 + k) & 0xFF for k in range(100))
            self.recs.append(record.build(record.RAW16, payload, seq=i, n_ch=128,
                                          offset=off))
            off += len(self.recs[-1])
        self.off = [128 * i for i in range(30)]
        self.end = off
        self.data = b"".join(self.recs)
        o = self.off
        # a range read: records 0-4, the hole, records 6-13, the damaged one, 15-29
        self.a = b"".join(r for i, r in enumerate(self.recs) if i not in (5, 14))
        # a read that was overtaken at offset 0 and lands on record 4
        self.b = b"".join(self.recs[4:5])
        h = "%x" % self.end
        self.ev = [
            "RESET 0 0",
            "CFG 1000 80 9 0 0",
            "DROP %x 80" % o[5],
            "BAD %x" % o[14],
            "START a 0 %x 0 0" % self.end,
            "SKIP a %x %x %s %s" % (o[5], o[6], h, h),
            "SKIP a %x %x %s %s" % (o[14], o[15], h, h),
            "DONE a %x 100 %x" % (self.end, len(self.a)),
            "START b 0 %x 0 0" % o[5],
            "SKIP b 0 %x %x %s" % (o[4], 0x1000, h),
            "DONE b %x %x 80" % (o[5], o[4]),
            "END 1 %x 0" % self.end,
        ]

    def errors(self, ev=None, a=None, b=None, data=None):
        return check(self.data if data is None else data,
                     "\n".join(self.ev if ev is None else ev),
                     self.a if a is None else a, self.b if b is None else b)[0]


def selftest():
    m = _Made()
    o, h = m.off, "%x" % m.end
    failures = []

    def verdict(name, ok, errs):
        print("  %s  %s%s" % ("pass" if ok else "FAIL", name,
                              "  (%s)" % errs[0] if errs else ""))
        if not ok:
            failures.append(name)

    def caught(name, word, **kw):
        errs = m.errors(**kw)
        verdict(name, any(word in e for e in errs), errs)

    def line(i, text):
        return m.ev[:i] + [text] + m.ev[i + 1:]

    errs = m.errors()
    verdict("clean set", not errs, errs)

    flipped = bytearray(m.a)
    flipped[200] ^= 1
    caught("a byte of the output changed", "bad CRC", a=bytes(flipped))
    other = record.build(record.RAW16, bytes(100), seq=2, n_ch=128, offset=o[2])
    caught("another record with a good CRC", "differs", a=m.a[:256] + other + m.a[384:])
    caught("a record missing from the output", "neither",
           a=m.a[:256] + m.a[384:], ev=line(7, "DONE a %s 100 %x" % (h, len(m.a) - 128)))
    caught("a record given twice", "neither",
           a=m.a[:384] + m.a[256:], ev=line(7, "DONE a %s 100 %x" % (h, len(m.a) + 128)))
    caught("a skip not reported", "neither", ev=line(5, "BAD ffff0000"))
    caught("lost counter too high", "counts", ev=line(7, "DONE a %s 180 %x" % (h, len(m.a))))
    caught("cur_off wrong", "cur_off", ev=line(7, "DONE a %x 100 %x" % (m.end + 128, len(m.a))))
    caught("dropped record given out", "not one the ring took",
           a=m.a[:640] + m.recs[5] + m.a[640:],
           ev=m.ev[:5] + m.ev[6:7] + ["DONE a %s 80 %x" % (h, len(m.a) + 128)] + m.ev[8:])
    caught("damaged record given out", "damaged",
           a=m.a[:13 * 128] + m.recs[14] + m.a[13 * 128:],
           ev=m.ev[:6] + ["DONE a %s 80 %x" % (h, len(m.a) + 128)] + m.ev[8:])
    short = m.a[:128] + m.a[256:]
    caught("a skip with no reason", "no reason", a=short,
           ev=m.ev[:5] + ["SKIP a %x %x %s %s" % (o[1], o[2], h, h)] + m.ev[5:7]
           + ["DONE a %s 180 %x" % (h, len(short))] + m.ev[8:])
    caught("a skip into the middle of a record", "land",
           ev=line(9, "SKIP b 0 %x 1000 %s" % (o[4] + 4, h)))
    caught("a skip that lands close to the writer", "too close",
           ev=line(9, "SKIP b 0 %x 1240 %s" % (o[4], h)))
    caught("a skip past the next block", "later block", b=b"",
           ev=m.ev[:9] + ["SKIP b 0 %x %s %s" % (o[5] + 512, h, h),
                          "DONE b %x %x 0" % (o[5] + 512, o[5] + 512)] + m.ev[11:])
    caught("drop count wrong", "ring_drops", ev=line(11, "END 2 %s 0" % h))
    caught("DROP that is no record", "no pushed record", ev=line(2, "DROP %x 40" % o[5]))
    caught("wr_done_off short", "wr_done_off", ev=line(11, "END 1 %x 0" % (m.end - 128)))
    caught("pushed stream damaged", ".in", data=m.data[:-1] + bytes([m.data[-1] ^ 1]))
    caught("bytes outside any read", "inside reads", a=m.a + m.recs[0])
    caught("no END", "no END", ev=m.ev[:-1])

    if failures:
        print("SELFTEST FAILED: %s" % ", ".join(failures))
        return 1
    print("SELFTEST PASSED")
    return 0


def check_prefix(prefix):
    try:
        files = {}
        for ext in ("in", "ev", "a", "b"):
            with open("%s.%s" % (prefix, ext), "rb") as handle:
                files[ext] = handle.read()
    except OSError as exc:
        print("check_ring.py: %s" % exc)
        return False
    if not files["in"] or not files["ev"]:
        print("%s: empty .in or .ev" % prefix)
        return False
    errors, counts = check(files["in"], files["ev"].decode("ascii"), files["a"], files["b"])
    print("%s: %s: %d pushed, %d dropped, %d reads, %d records out, %d skips"
          % (os.path.basename(prefix), "FAIL" if errors else "ok", counts["pushed"],
             counts["dropped"], counts["reads"], counts["out"], counts["skips"]))
    for message in errors[:15]:
        print("  ERROR " + message)
    return not errors


def main(argv):
    if not argv:
        print(__doc__)
        return 2
    if argv == ["selftest"]:
        return selftest()
    results = [check_prefix(p) for p in argv]
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
