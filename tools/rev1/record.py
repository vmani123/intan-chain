#!/usr/bin/env python3
"""Build, parse and check version-3 records (docs/rev1/DESIGN.md section 3).

This is the check that does not share code with the RTL: testbenches write the
bytes they got and this file judges them. Standard library only.

    record.py check FILE [options]     check a file of concatenated records
    record.py selftest                 damage good records, expect each caught

A CRC computed over wrong data still checks, so "check" can also compare the
contents with an expectation file written from a testbench's own stimulus, one
line per record:

    type flags seq n_ch t_cap payload

all hexadecimal without prefix, payload two digits per byte or "-" when empty.
"""

import argparse
import struct
import sys
import zlib
from collections import namedtuple

MAGIC = 0xA55A
HDR_LEN = 24
RAW16, COMPRESSED, SENSOR, TIME, STATUS = 0, 2, 3, 4, 5

MAX_PAYLOAD = 256
MASK32 = 0xFFFFFFFF
CLASSES = ("EMG", "SENSOR0", "SENSOR1", "TIME", "STATUS")

_HDR = struct.Struct("<HBBIIIHHI")   # magic type flags seq t_cap t_tx n_ch len offset

Record = namedtuple("Record", "pos type flags seq t_cap t_tx n_ch payload_len "
                              "offset payload padding crc crc_ok length raw")


class RecordError(ValueError):
    """The record cannot be delimited. code: magic, length or truncated."""

    def __init__(self, code, pos, message):
        super().__init__("%s at byte %d: %s" % (code, pos, message))
        self.code = code
        self.pos = pos


def crc(raw_without_crc):
    """zlib CRC-32 of header, payload and padding with t_tx taken as zero."""
    data = bytearray(raw_without_crc)
    data[12:16] = bytes(len(data[12:16]))
    return zlib.crc32(bytes(data))


def build(rtype, payload, *, seq=0, t_cap=0, n_ch=0, offset=0, flags=0, t_tx=0):
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload of %d bytes, at most %d" % (len(payload), MAX_PAYLOAD))
    body = _HDR.pack(MAGIC, rtype, flags, seq & MASK32, t_cap & MASK32,
                     t_tx & MASK32, n_ch, len(payload), offset & MASK32)
    body += payload + bytes(-len(payload) % 4)
    return body + struct.pack("<I", crc(body))


def parse(buf, pos=0):
    left = len(buf) - pos
    if left < HDR_LEN:
        raise RecordError("truncated", pos, "%d bytes left, a header needs %d" % (left, HDR_LEN))
    magic, rtype, flags, seq, t_cap, t_tx, n_ch, plen, offset = _HDR.unpack_from(buf, pos)
    if magic != MAGIC:
        raise RecordError("magic", pos, "0x%04X instead of 0x%04X" % (magic, MAGIC))
    if plen > MAX_PAYLOAD:
        raise RecordError("length", pos, "payload_len %d" % plen)
    padded = plen + (-plen % 4)
    length = HDR_LEN + padded + 4
    if left < length:
        raise RecordError("truncated", pos, "%d bytes left, the record needs %d" % (left, length))
    raw = bytes(buf[pos:pos + length])
    stored = struct.unpack_from("<I", raw, length - 4)[0]
    return Record(pos, rtype, flags, seq, t_cap, t_tx, n_ch, plen, offset,
                  raw[HDR_LEN:HDR_LEN + plen], raw[HDR_LEN + plen:length - 4],
                  stored, stored == crc(raw[:-4]), length, raw)


def iter_records(buf, pos=0):
    while pos < len(buf):
        rec = parse(buf, pos)
        yield rec
        pos += rec.length


def _legal(rec):
    if rec.type not in (RAW16, COMPRESSED, SENSOR, TIME, STATUS):
        return False
    return rec.type != SENSOR or rec.n_ch <= 1


def seq_class(rec):
    if not _legal(rec):
        raise ValueError("record of illegal type %d has no sequence class" % rec.type)
    if rec.type in (RAW16, COMPRESSED):
        return "EMG"
    if rec.type == SENSOR:
        return "SENSOR%d" % rec.n_ch
    return "TIME" if rec.type == TIME else "STATUS"


def _strict_faults(rec):
    n = rec.payload_len
    if rec.type == RAW16 and n != 2 * rec.n_ch:
        yield "RAW16 payload_len %d with n_ch %d" % (n, rec.n_ch)
    if rec.type == COMPRESSED and n > 252:
        yield "COMPRESSED payload_len %d" % n
    if rec.type == SENSOR and rec.n_ch <= 1 and n != (14, 7)[rec.n_ch]:
        yield "SENSOR device %d payload_len %d" % (rec.n_ch, n)
    if rec.type == TIME and n != 12:
        yield "TIME payload_len %d" % n
    if rec.type == STATUS and n != 28:
        yield "STATUS payload_len %d" % n
    if rec.type in (SENSOR, TIME, STATUS) and rec.flags:
        yield "flags 0x%02X on type %d" % (rec.flags, rec.type)
    if rec.type == COMPRESSED and rec.flags & 0x04:
        yield "KEYFRAME on a COMPRESSED record"


def _expect_fault(rec, line):
    """What differs between a record and its expectation line, or None."""
    fields = line.split()
    try:
        if len(fields) != 6:
            raise ValueError
        numbers = [int(f, 16) for f in fields[:5]]
        payload = b"" if fields[5] == "-" else bytes.fromhex(fields[5])
    except ValueError:
        return "expectation line is malformed"
    names = ("type", "flags", "seq", "n_ch", "t_cap")
    got = (rec.type, rec.flags, rec.seq, rec.n_ch, rec.t_cap)
    for name, have, want in zip(names, got, numbers):
        if have != want:
            return "%s is %X, expected %X" % (name, have, want)
    if rec.payload != payload:
        if len(rec.payload) != len(payload):
            return "payload has %d bytes, expected %d" % (len(rec.payload), len(payload))
        k = next(i for i in range(len(payload)) if rec.payload[i] != payload[i])
        return "payload byte %d is %02X, expected %02X" % (k, rec.payload[k], payload[k])
    return None


def check(buf, *, first_offset=None, first_seq=None, seq_resets=0, count=None,
          t_tx_zero=False, strict=False, expect=None):
    records, errors = [], []

    def error(code, pos, message):
        errors.append((code, pos, message))

    if len(buf) == 0 and count != 0:
        error("empty", 0, "no bytes")

    next_off = first_offset
    next_seq = {}
    resets = dict.fromkeys(CLASSES, 0)
    lines = None if expect is None else [s.strip() for s in expect if s.strip()]

    pos = 0
    while pos < len(buf):
        try:
            rec = parse(buf, pos)
        except RecordError as exc:
            error(exc.code, pos, "%s; %d bytes left unchecked" % (exc, len(buf) - pos))
            break
        n = len(records)
        records.append(rec)
        pos += rec.length
        where = "record %d" % n

        if not _legal(rec):
            error("type", rec.pos, "%s: type %d, n_ch %d" % (where, rec.type, rec.n_ch))
        if rec.flags & 0xF8:
            error("flags", rec.pos, "%s: flags 0x%02X" % (where, rec.flags))
        if any(rec.padding):
            error("padding", rec.pos, "%s: padding %s" % (where, rec.padding.hex()))
        if not rec.crc_ok:
            error("crc", rec.pos, "%s: stored 0x%08X, computed 0x%08X"
                  % (where, rec.crc, crc(rec.raw[:-4])))

        if next_off is not None and rec.offset != next_off & MASK32:
            error("offset", rec.pos, "%s: offset 0x%08X, expected 0x%08X"
                  % (where, rec.offset, next_off & MASK32))
        next_off = (rec.offset + rec.length) & MASK32

        if _legal(rec):
            cls = seq_class(rec)
            want = next_seq.get(cls, first_seq)
            if want is not None and rec.seq != want & MASK32:
                if cls in next_seq and rec.seq == 0 and resets[cls] < seq_resets:
                    resets[cls] += 1
                else:
                    error("seq", rec.pos, "%s: %s seq %d, expected %d"
                          % (where, cls, rec.seq, want & MASK32))
            next_seq[cls] = (rec.seq + 1) & MASK32

        if t_tx_zero and rec.t_tx:
            error("t_tx", rec.pos, "%s: t_tx 0x%08X" % (where, rec.t_tx))
        if strict:
            for fault in _strict_faults(rec):
                error("strict", rec.pos, "%s: %s" % (where, fault))
        if lines is not None and n < len(lines):
            fault = _expect_fault(rec, lines[n])
            if fault:
                error("expect", rec.pos, "%s: %s" % (where, fault))

    if count is not None and len(records) != count:
        error("count", pos, "%d records, expected %d" % (len(records), count))
    if lines is not None and len(records) != len(lines):
        error("expect", pos, "%d records, %d expectation lines" % (len(records), len(lines)))

    return records, errors


# ----------------------------------------------------------------------------
# selftest
# ----------------------------------------------------------------------------

_SELF_PLAN = (
    # type, n_ch, payload bytes
    (RAW16, 128, 256), (SENSOR, 0, 14), (SENSOR, 1, 7), (TIME, 0, 12),
    (STATUS, 0, 28), (COMPRESSED, 128, 0), (COMPRESSED, 128, 1), (SENSOR, 0, 2),
    (SENSOR, 1, 3), (TIME, 0, 4), (RAW16, 128, 255), (STATUS, 0, 256),
    (RAW16, 128, 256),
)


def _self_stream(first_offset=0):
    """A clean stream as a list of records' bytes."""
    seqs = dict.fromkeys(CLASSES, 0)
    out, offset = [], first_offset
    for i, (rtype, n_ch, plen) in enumerate(_SELF_PLAN):
        cls = {RAW16: "EMG", COMPRESSED: "EMG", SENSOR: "SENSOR%d" % n_ch,
               TIME: "TIME", STATUS: "STATUS"}[rtype]
        payload = bytes((i * 29 + k * 7 + 1) & 0xFF for k in range(plen))
        out.append(build(rtype, payload, seq=seqs[cls], t_cap=0x01020304 * (i + 1),
                         n_ch=n_ch, offset=offset))
        seqs[cls] += 1
        offset = (offset + len(out[-1])) & MASK32
    return out


def _expect_lines(stream):
    return ["%x %x %x %x %x %s" % (r.type, r.flags, r.seq, r.n_ch, r.t_cap,
                                   r.payload.hex() or "-")
            for r in iter_records(b"".join(stream))]


def _resign(raw):
    body = bytes(raw[:-4])
    return body + struct.pack("<I", crc(body))


def _patched(raw, at, data, resign=True):
    new = bytearray(raw)
    new[at:at + len(data)] = data
    return _resign(new) if resign else bytes(new)


def _field(raw, at, size):
    return int.from_bytes(raw[at:at + size], "little")


def selftest():
    failures = []
    cases = [0]
    clean = _self_stream()
    lines = _expect_lines(clean)

    def verdict(name, ok, codes):
        cases[0] += 1
        print("  %s  %s  (%s)" % ("pass" if ok else "FAIL", name,
                                  ",".join(sorted(codes)) or "no error"))
        if not ok:
            failures.append(name)

    def run(stream, **kw):
        data = stream if isinstance(stream, bytes) else b"".join(stream)
        return {e[0] for e in check(data, **kw)[1]}

    def caught(name, code, stream, **kw):
        codes = run(stream, **kw)
        verdict(name, code in codes, codes)

    def quiet(name, stream, **kw):
        codes = run(stream, **kw)
        verdict(name, not codes, codes)

    def swap_in(i, new):
        return clean[:i] + [new] + clean[i + 1:]

    quiet("clean stream", clean, first_offset=0, first_seq=0, count=len(clean),
          t_tx_zero=True, expect=lines)

    caught("magic byte changed", "magic", swap_in(3, _patched(clean[3], 0, b"\x00", False)))
    caught("payload_len 257", "length",
           swap_in(3, _patched(clean[3], 18, struct.pack("<H", 257), False)))
    caught("last byte removed", "truncated", b"".join(clean)[:-1])
    caught("stray byte appended", "truncated", b"".join(clean) + b"\x00")

    # record 6 has one payload byte and three padding bytes
    for name, at in (("type", 2), ("flags", 3), ("seq", 4), ("t_cap", 8), ("n_ch", 16),
                     ("offset", 20), ("payload", 24), ("padding", 25),
                     ("crc", len(clean[6]) - 1)):
        bad = _patched(clean[6], at, bytes([clean[6][at] ^ 0x01]), False)
        caught("flipped bit in " + name, "crc", swap_in(6, bad))

    caught("type 1", "type", swap_in(3, _patched(clean[3], 2, b"\x01")))
    caught("sensor device 2", "type", swap_in(1, _patched(clean[1], 16, b"\x02")))
    caught("flags 0x08", "flags", swap_in(3, _patched(clean[3], 3, b"\x08")))
    caught("non-zero padding", "padding", swap_in(6, _patched(clean[6], 25, b"\x01")))
    caught("offset + 4", "offset",
           swap_in(4, _patched(clean[4], 20, struct.pack("<I", _field(clean[4], 20, 4) + 4))))

    recs = list(iter_records(b"".join(clean)))
    for cls in CLASSES:
        i = max(k for k, r in enumerate(recs) if seq_class(r) == cls)
        bad = _patched(clean[i], 4, struct.pack("<I", recs[i].seq + 1))
        caught("seq + 1, class " + cls, "seq", swap_in(i, bad))

    caught("record removed", "offset", clean[:4] + clean[5:])
    caught("record repeated", "offset", clean[:5] + clean[4:])
    caught("neighbours swapped", "offset", clean[:4] + [clean[5], clean[4]] + clean[6:])

    last_emg = max(k for k, r in enumerate(recs) if seq_class(r) == "EMG")
    restart = swap_in(last_emg, _patched(clean[last_emg], 4, bytes(4)))
    caught("class restarts at 0, no reset allowed", "seq", restart)
    quiet("class restarts at 0, one reset allowed", restart, seq_resets=1)

    timed = swap_in(2, _patched(clean[2], 12, struct.pack("<I", 0x12345678), False))
    quiet("t_tx set, not required zero", timed)
    caught("t_tx set, required zero", "t_tx", timed, t_tx_zero=True)

    caught("empty input", "empty", b"")
    quiet("empty input, count 0", b"", count=0)
    caught("wrong count", "count", clean, count=len(clean) + 1)
    caught("wrong first_offset", "offset", clean, first_offset=4)
    caught("wrong first_seq", "seq", clean, first_seq=1)
    changed = _patched(clean[0], 30, bytes([clean[0][30] ^ 0x80]))
    caught("payload changed and re-signed", "expect", swap_in(0, changed), expect=lines)
    caught("expectation line missing", "expect", clean, expect=lines[:-1])

    short = build(RAW16, recs[0].payload[:254], seq=recs[0].seq, t_cap=recs[0].t_cap,
                  n_ch=128, offset=recs[0].offset)
    caught("RAW16 with payload_len 254", "strict", [short], strict=True)

    quiet("offsets wrap past 2^32", _self_stream(0xFFFFFF00),
          first_offset=0xFFFFFF00, first_seq=0)

    one = build(SENSOR, b"\x11\x22\x33", seq=5, t_cap=0x89ABCDEF, n_ch=1, offset=0x40)
    missed, noisy = [], []
    for bit in range(8 * len(one)):
        bad = bytearray(one)
        bad[bit // 8] ^= 1 << (bit % 8)
        codes = run(bytes(bad))
        if 12 <= bit // 8 < 16:
            if codes:
                noisy.append(bit)
        elif not codes:
            missed.append(bit)
    verdict("every single bit of a %d-byte record" % len(one),
            len(one) == 32 and not missed and not noisy,
            {"missed bit %d" % b for b in missed} | {"error in t_tx bit %d" % b for b in noisy})

    if failures:
        print("SELFTEST FAILED: %d of %d cases" % (len(failures), cases[0]))
        return 1
    print("SELFTEST PASSED")
    return 0


# ----------------------------------------------------------------------------
# command
# ----------------------------------------------------------------------------

def _number(text):
    return int(text, 0)


def _report(buf, records, errors, max_errors):
    print("%d records, %d bytes" % (len(records), len(buf)))
    for cls in CLASSES:
        seqs = [r.seq for r in records if _legal(r) and seq_class(r) == cls]
        if seqs:
            print("  %-8s %5d records, seq %d to %d" % (cls, len(seqs), seqs[0], seqs[-1]))
    if records:
        print("  offset 0x%08X to 0x%08X" % (records[0].offset, records[-1].offset))
    for code, pos, message in errors[:max(max_errors, 0)]:
        print("ERROR %-9s byte %d: %s" % (code, pos, message))
    print("%d errors" % len(errors))


def main(argv=None):
    parser = argparse.ArgumentParser(prog="record.py", description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    cmd = sub.add_parser("check", help="check a file of records")
    cmd.add_argument("file")
    cmd.add_argument("--first-offset", type=_number)
    cmd.add_argument("--first-seq", type=_number)
    cmd.add_argument("--seq-resets", type=_number, default=0)
    cmd.add_argument("--count", type=_number)
    cmd.add_argument("--t-tx-zero", action="store_true")
    cmd.add_argument("--strict", action="store_true")
    cmd.add_argument("--expect", metavar="FILE")
    cmd.add_argument("--max-errors", type=_number, default=20)
    sub.add_parser("selftest", help="prove that the checks can fail")
    try:
        args = parser.parse_args(argv)
    except SystemExit as exc:
        return exc.code

    if args.command == "selftest":
        return selftest()

    try:
        with open(args.file, "rb") as handle:
            buf = handle.read()
        expect = None
        if args.expect is not None:
            with open(args.expect, "r", encoding="ascii") as handle:
                expect = handle.read().splitlines()
    except (OSError, UnicodeDecodeError) as exc:
        print("record.py: %s" % exc, file=sys.stderr)
        return 2

    records, errors = check(buf, first_offset=args.first_offset, first_seq=args.first_seq,
                            seq_resets=args.seq_resets, count=args.count,
                            t_tx_zero=args.t_tx_zero, strict=args.strict, expect=expect)
    _report(buf, records, errors, args.max_errors)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
