#!/usr/bin/env python3
"""Judge the records the codec RTL sent (docs/rev1/briefs/C2.md section 3.6).

Standard library only. It holds no codec code: the reference is codec_ref.py
and the record format is record.py.

    check_codec.py check BIN EXP [--state FILE] [--other N] [--need KIND=N ...]
                                 [--max-errors N]
    check_codec.py selftest

The testbench writes EXP from its own stimulus, one event a line, in the order
things happened, all numbers hexadecimal:

    C 0|1                   codec_en changed
    K hhhh                  key_interval changed
    R                       clear strobe
    S r tttttttt <values>   accepted sample: flag_realistic, t_cap, 128 x 4 digits
    D tttttttt              dropped sample and its tick

The reference encoder is run on the same events, and its records are compared
with those of BIN. One reference decoder is fed the records of BIN and must give
back every sample. Exit 0 = no error, 1 = any error, 2 = bad usage or a file
that cannot be read.
"""

import argparse
import sys

import codec_ref
import record

KINDS = ("off", "keyframe", "coded", "fallback", "clear", "dropped")
NCH = codec_ref.NCH
EMG = (codec_ref.RAW16, codec_ref.COMPRESSED)


class BadFile(ValueError):
    """EXP cannot be read."""


def parse_events(lines):
    events = []
    for number, line in enumerate(lines, 1):
        f = line.split()
        if not f:
            continue
        try:
            if f[0] in ("C", "K") and len(f) == 2:
                events.append((f[0], int(f[1], 16)))
            elif f[0] == "R" and len(f) == 1:
                events.append(("R",))
            elif f[0] == "S" and len(f) == 4 and len(f[3]) == 4 * NCH:
                values = [codec_ref.wrap16(int(f[3][i:i + 4], 16))
                          for i in range(0, 4 * NCH, 4)]
                events.append(("S", int(f[1], 16), int(f[2], 16), values))
            elif f[0] == "D" and len(f) == 2:
                events.append(("D", int(f[1], 16)))
            else:
                raise ValueError
        except ValueError:
            raise BadFile("line %d of the expectation file is malformed" % number)
    return events


def kind_of(rec):
    """Which of the four forms an EMG record of the RTL is in, or None."""
    if rec.type == codec_ref.COMPRESSED:
        return "coded"
    if not rec.flags & codec_ref.F_CODEC:
        return "off"
    return "keyframe" if rec.flags & codec_ref.F_KEYFRAME else "fallback"


def state_faults(lines, state):
    """Differences between a dump of the state memory and the model's state."""
    lines = [s.strip() for s in lines if s.strip()]
    if len(lines) != NCH:
        yield "%d lines, expected %d" % (len(lines), NCH)
        return
    if len(state.ch) != NCH:
        yield "the model has no state: no keyframe was sent"
        return
    fields = (("x1", 0, 16), ("A", 16, 20), ("cost[0]", 36, 21),
              ("cost[1]", 57, 21), ("cost[2]", 78, 21), ("cost[3]", 99, 21))
    for c, (text, want) in enumerate(zip(lines, state.dump())):
        try:
            if len(text) != 30:
                raise ValueError
            word = int(text, 16)
        except ValueError:
            yield "channel %d: %r is not 30 hex digits" % (c, text)
            continue
        for (name, at, width), value in zip(fields, want):
            got = (word >> at) & ((1 << width) - 1)
            if got != value & ((1 << width) - 1):
                yield "channel %d %s is %X, expected %X" \
                    % (c, name, got, value & ((1 << width) - 1))


def check(buf, exp_lines, state_lines=None, other=0, need=None):
    """Returns (counts of each kind, list of (code, record number, message))."""
    events = parse_events(exp_lines)
    errors = []
    counts = dict.fromkeys(KINDS, 0)
    counts["clear"] = sum(e[0] == "R" for e in events)
    counts["dropped"] = sum(e[0] == "D" for e in events)
    samples = sum(e[0] == "S" for e in events)
    dropped_ticks = {e[1] for e in events if e[0] == "D"}

    def error(code, number, message):
        errors.append((code, number, message))

    records, faults = record.check(buf, first_offset=0, first_seq=0,
                                   seq_resets=counts["clear"], t_tx_zero=True,
                                   strict=True)
    for code, pos, message in faults:
        error("record", None, "%s at byte %d: %s" % (code, pos, message))

    enc = codec_ref.StreamEncoder(256, codec_on=False)
    dec = codec_ref.StreamDecoder()
    at = 0                          # next event

    def apply_until_sample():
        nonlocal at
        while at < len(events):
            event = events[at]
            at += 1
            if event[0] == "C":
                enc.set_codec(bool(event[1]))
            elif event[0] == "K":
                enc.key_interval = event[1]
            elif event[0] == "R":
                enc.clear()
            elif event[0] == "S":
                return event
        return None

    emg = others = 0
    for n, rec in enumerate(records):
        sent = codec_ref.Record(rec.seq, rec.type, rec.flags, rec.payload,
                                rec.offset, rec.n_ch)
        if rec.type not in EMG:
            others += 1
            enc.other_record(rec.payload_len)
            dec.push(sent)
            continue
        emg += 1
        counts[kind_of(rec)] += 1
        if rec.t_cap in dropped_ticks:
            error("dropped", n, "carries the t_cap %08X of a dropped sample" % rec.t_cap)
        event = apply_until_sample()
        if event is None:
            continue                # reported as "count" below
        _, realistic, tcap, values = event
        want = enc.encode(values)
        flags = want.flags | realistic
        for code, got, expected in (("type", rec.type, want.type),
                                    ("flags", rec.flags, flags),
                                    ("length", rec.payload_len, len(want.payload)),
                                    ("seq", rec.seq, want.seq),
                                    ("offset", rec.offset, want.offset),
                                    ("t_cap", rec.t_cap, tcap),
                                    ("n_ch", rec.n_ch, want.n_ch)):
            if got != expected:
                error(code, n, "%s is %X, expected %X" % (code, got, expected))
        if rec.payload != want.payload:
            first = next((i for i, (a, b) in enumerate(zip(rec.payload, want.payload))
                          if a != b), min(len(rec.payload), len(want.payload)))
            error("payload", n, "first differing byte is %d" % first)
        try:
            decoded = dec.push(sent)
        except ValueError as exc:
            decoded = None
            error("decode", n, str(exc))
        if decoded != values:
            if decoded is None:
                error("decode", n, "the decoder gives nothing")
            else:
                c = next(i for i in range(NCH) if decoded[i] != values[i])
                error("decode", n, "channel %d decodes to %d, fed %d"
                      % (c, decoded[c], values[c]))

    while apply_until_sample() is not None:
        pass
    if emg != samples:
        error("count", None, "%d EMG records, %d accepted samples" % (emg, samples))
    if others != other:
        error("other", None, "%d records of other types, expected %d" % (others, other))
    if state_lines is not None:
        for message in state_faults(state_lines, enc.state):
            error("state", None, message)
    for kind, minimum in (need or {}).items():
        if counts[kind] < minimum:
            error("need", None, "%d of kind %s, at least %d needed"
                  % (counts[kind], kind, minimum))
    return counts, errors


# ----------------------------------------------------------------------------
# selftest
# ----------------------------------------------------------------------------

class _Stream:
    """A clean run made with the reference: records, events and final state."""

    def __init__(self):
        self.enc = codec_ref.StreamEncoder(256, codec_on=False)
        self.records = []           # record bytes
        self.lines = []
        self.tick = 0x1000

    def _build(self, rec, flags, tcap):
        return record.build(rec.type, rec.payload, seq=rec.seq, t_cap=tcap,
                            n_ch=NCH, offset=rec.offset, flags=flags)

    def sample(self, values, realistic=0):
        self.tick += 6000
        flags_line = "".join("%04x" % (v & 0xFFFF) for v in values)
        self.lines.append("S %x %08x %s" % (realistic, self.tick, flags_line))
        rec = self.enc.encode(values)
        self.records.append(self._build(rec, rec.flags | realistic, self.tick))

    def drop(self):
        self.tick += 10
        self.lines.append("D %08x" % self.tick)

    def codec(self, on):
        self.lines.append("C %x" % on)
        self.enc.set_codec(bool(on))

    def interval(self, value):
        self.lines.append("K %04x" % value)
        self.enc.key_interval = value

    def clear(self):
        self.lines.append("R")
        self.enc.clear()

    def other(self):
        raw = record.build(record.SENSOR, bytes(range(14)), offset=self.enc.offset)
        self.records.append(raw)
        self.enc.other_record(14)

    def state_lines(self):
        out = []
        for x1, a, c0, c1, c2, c3 in self.enc.state.dump():
            word = ((x1 & 0xFFFF) | a << 16 | c0 << 36 | c1 << 57
                    | c2 << 78 | c3 << 99)
            out.append("%030x" % word)
        return out


def _clean_stream():
    rng = codec_ref.Rand(7)
    quiet = codec_ref.sig_quiet(rng, 40)
    loud = codec_ref.sig_worst(rng, 6)
    s = _Stream()
    for row in quiet[0:4]:
        s.sample(row, 1)
    s.codec(1)
    s.interval(8)
    for row in quiet[4:20]:
        s.sample(row)
    s.drop()
    s.other()
    for row in loud:
        s.sample(row)
    s.clear()
    for row in quiet[20:28]:
        s.sample(row)
    s.interval(5)
    s.codec(0)
    s.codec(1)
    for row in quiet[28:40]:
        s.sample(row)
    return s


def selftest():
    s = _clean_stream()
    need = {"off": 4, "keyframe": 4, "coded": 20, "fallback": 3, "clear": 1, "dropped": 1}
    state = s.state_lines()
    failures = []
    cases = [0]

    def run(records=None, state_lines=None, need_now=need):
        data = b"".join(s.records if records is None else records)
        return {e[0] for e in check(data, s.lines, state_lines or state,
                                    other=1, need=need_now)[1]}

    def verdict(name, ok, codes):
        cases[0] += 1
        print("  %s  %s  (%s)" % ("pass" if ok else "FAIL", name,
                                  ",".join(sorted(codes)) or "no error"))
        if not ok:
            failures.append(name)

    def caught(name, wanted, **kw):
        codes = run(**kw)
        verdict(name, set(wanted) <= codes, codes)

    codes = run()
    verdict("clean stream", not codes and len(s.records) >= 41, codes)

    parsed = [record.parse(raw) for raw in s.records]

    def first(kind):
        return next(i for i, r in enumerate(parsed)
                    if r.type in EMG and kind_of(r) == kind)

    def swapped(i, **change):
        r = parsed[i]
        f = dict(rtype=r.type, payload=r.payload, seq=r.seq, t_cap=r.t_cap,
                 n_ch=r.n_ch, offset=r.offset, flags=r.flags)
        f.update(change)
        rtype = f.pop("rtype")
        payload = f.pop("payload")
        return s.records[:i] + [record.build(rtype, payload, **f)] + s.records[i + 1:]

    i = first("coded")
    payload = bytearray(parsed[i].payload)
    payload[3] ^= 0x10
    caught("a bit in a coded payload", ("payload", "decode"),
           records=swapped(i, payload=bytes(payload)))
    k = first("keyframe")
    caught("KEYFRAME bit cleared", ("flags",),
           records=swapped(k, flags=parsed[k].flags & ~codec_ref.F_KEYFRAME))
    values = [e for e in parse_events(s.lines) if e[0] == "S"]
    emg_number = sum(r.type in EMG for r in parsed[:i])
    caught("a coded sample sent raw", ("type",),
           records=swapped(i, rtype=codec_ref.RAW16,
                           payload=codec_ref.raw_payload(values[emg_number][3])))
    caught("t_cap + 1", ("t_cap",), records=swapped(i, t_cap=parsed[i].t_cap + 1))
    caught("last record removed", ("count",), records=s.records[:-1])
    last = parsed[-1]
    ghost = record.build(codec_ref.RAW16, bytes(256), seq=last.seq + 1, n_ch=NCH,
                         t_cap=int(next(x for x in s.lines if x[0] == "D").split()[1], 16),
                         offset=last.offset + last.length)
    caught("record of a dropped sample added", ("dropped",),
           records=s.records + [ghost])
    word = int(state[127], 16) ^ (1 << 119)
    caught("top bit of cost[3] of channel 127", ("state",),
           state_lines=state[:127] + ["%030x" % word])
    caught("a need that is not met", ("need",), need_now={"fallback": 1000})
    extra = record.build(record.SENSOR, bytes(14), seq=1,
                         offset=last.offset + last.length)
    caught("an extra non-EMG record", ("other",), records=s.records + [extra])
    raw = bytearray(s.records[i])
    raw[record.HDR_LEN + 2] ^= 0x01
    caught("a payload bit without re-signing", ("record",),
           records=s.records[:i] + [bytes(raw)] + s.records[i + 1:])

    if failures:
        print("SELFTEST FAILED: %d of %d cases" % (len(failures), cases[0]))
        return 1
    print("SELFTEST PASSED")
    return 0


# ----------------------------------------------------------------------------
# command
# ----------------------------------------------------------------------------

def _need(text):
    kind, _, number = text.partition("=")
    if kind not in KINDS or not number.isdigit():
        raise argparse.ArgumentTypeError("KIND=N with KIND one of %s" % ", ".join(KINDS))
    return kind, int(number)


def main(argv=None):
    parser = argparse.ArgumentParser(prog="check_codec.py",
                                     description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    cmd = sub.add_parser("check", help="check the records of a testbench run")
    cmd.add_argument("bin")
    cmd.add_argument("exp")
    cmd.add_argument("--state", metavar="FILE")
    cmd.add_argument("--other", type=int, default=0)
    cmd.add_argument("--need", type=_need, action="append", default=[], metavar="KIND=N")
    cmd.add_argument("--max-errors", type=int, default=20)
    sub.add_parser("selftest", help="prove that the checks can fail")
    try:
        args = parser.parse_args(argv)
    except SystemExit as exc:
        return exc.code

    if args.command == "selftest":
        return selftest()

    try:
        with open(args.bin, "rb") as handle:
            buf = handle.read()
        with open(args.exp, "r", encoding="ascii") as handle:
            exp = handle.read().splitlines()
        state = None
        if args.state is not None:
            with open(args.state, "r", encoding="ascii") as handle:
                state = handle.read().splitlines()
        counts, errors = check(buf, exp, state, args.other, dict(args.need))
    except (OSError, UnicodeDecodeError, BadFile) as exc:
        print("check_codec.py: %s" % exc, file=sys.stderr)
        return 2

    print("  ".join("%s %d" % (kind, counts[kind]) for kind in KINDS))
    for code, number, message in errors[:max(args.max_errors, 0)]:
        print("ERROR %-8s %s%s" % (code, "" if number is None
                                   else "record %d: " % number, message))
    print("%d errors" % len(errors))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
