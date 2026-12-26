#!/usr/bin/env python3
"""Judge what link_tx put on the wire against what it was given (Rev1).

    check_link.py check PREFIX      reads PREFIX.live, .bf, .drop and .xfer
    check_link.py selftest          damage a good set, expect each damage caught

PREFIX.live  every live record offered: u32 clock of its last byte, u32 length,
             the bytes (t_tx zero)
PREFIX.bf    every backfill record taken: u32 clock of its first byte, u32
             length, the bytes
PREFIX.drop  text lines:  D clock offset_hex length      a live record dropped
                          C clock live bf drops bytes xfers   the DUT's counters
                          R clock lo hi      reset; live records lo..hi-1 that
                                             never arrived were held and lost
PREFIX.xfer  per delivered transfer: u32 length, tick at chip select falling,
             tick at the end of WR_DONE, tick step per clock, tag, clock, then
             the bytes. tag 0: no padding, 1: always padded to 1420, 2: either.
             A length of all ones marks a reset.

All words little-endian. Standard library only; record.py does the parsing.
"""

import os
import struct
import sys
import tempfile
from collections import namedtuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import record  # noqa: E402

MAX_XFER = 1420
MARKER = 0xFFFFFFFF
MASK32 = 0xFFFFFFFF
LIVE_FIRST_SLACK = 4        # clocks from a record's last byte until it counts

Xfer = namedtuple("Xfer", "t0 t1 step tag cyc data")


def read_records(buf, what, errors):
    """[(clock, raw)] from a .live or .bf file."""
    out, pos = [], 0
    while pos < len(buf):
        if pos + 8 > len(buf):
            errors.append("%s file is cut short" % what)
            break
        cyc, n = struct.unpack_from("<II", buf, pos)
        raw = bytes(buf[pos + 8:pos + 8 + n])
        pos += 8 + n
        try:
            rec = record.parse(raw)
            if rec.length != n or not rec.crc_ok or rec.t_tx:
                errors.append("%s record %d is not a good record" % (what, len(out)))
        except record.RecordError as exc:
            errors.append("%s record %d: %s" % (what, len(out), exc))
        out.append((cyc, raw))
    return out


def read_xfers(buf, errors):
    """Xfer entries, with None where a reset happened."""
    out, pos = [], 0
    while pos < len(buf):
        if pos + 24 > len(buf):
            errors.append("transfer file is cut short")
            break
        n, t0, t1, step, tag, cyc = struct.unpack_from("<6I", buf, pos)
        pos += 24
        if n == MARKER:
            out.append(None)
            continue
        if pos + n > len(buf):
            errors.append("transfer file is cut short")
            break
        out.append(Xfer(t0, t1, step, tag, cyc, bytes(buf[pos:pos + n])))
        pos += n
    return out


def split_transfer(x, name, errors):
    """The records of one transfer, which must be all of it but zero padding."""
    n = len(x.data)
    if n % 4 or n < 28 or n > MAX_XFER:
        errors.append("%s: length %d" % (name, n))
    recs, pos = [], 0
    while pos < n and x.data[pos:pos + 2] == b"\x5a\xa5":
        try:
            rec = record.parse(x.data, pos)
        except record.RecordError as exc:
            errors.append("%s: not whole records (%s)" % (name, exc))
            return recs
        recs.append(rec)
        pos += rec.length
    if not recs:
        errors.append("%s: does not begin with a record" % name)
    rest = x.data[pos:]
    if any(rest):
        errors.append("%s: bytes after the last record are not zero" % name)
    if rest and (n != MAX_XFER or x.tag == 0):
        errors.append("%s: padded although not xfer_fixed" % name)
    if x.tag == 1 and n != MAX_XFER:
        errors.append("%s: xfer_fixed but %d bytes" % (name, n))
    return recs


def check(live_buf, bf_buf, drop_text, xfer_buf):
    """Returns (errors, statistics)."""
    errors = []
    live = read_records(live_buf, "live", errors)
    bf = read_records(bf_buf, "backfill", errors)
    xfers = read_xfers(xfer_buf, errors)

    index = {}                              # offset -> (kind, number)
    for kind, entries in (("live", live), ("bf", bf)):
        for i, (_, raw) in enumerate(entries):
            if len(raw) < record.HDR_LEN:       # already reported above
                continue
            off = struct.unpack_from("<I", raw, 20)[0]
            if off in index:
                errors.append("generator: offset 0x%08X used twice" % off)
            index[off] = (kind, i)

    drops, counts, resets = [], [], []      # drops: (clock, live number)
    for line in drop_text.splitlines():
        f = line.split()
        if not f:
            continue
        if f[0] == "D":
            who = index.get(int(f[2], 16))
            if who is None or who[0] != "live":
                errors.append("drop report for an unknown record: " + line)
                continue
            if len(live[who[1]][1]) != int(f[3]):
                errors.append("drop report with the wrong length: " + line)
            drops.append((int(f[1]), who[1]))
        elif f[0] == "C":
            counts.append([int(v) for v in f[1:]])
        elif f[0] == "R":
            resets.append([int(v) for v in f[1:]])
        else:
            errors.append("unknown line in the drop file: " + line)

    dropped = set()
    for _, i in drops:
        if i in dropped:
            errors.append("live record %d reported dropped twice" % i)
        dropped.add(i)

    got = {"live": set(), "bf": set()}
    last = {"live": -1, "bf": -1}
    latest_bf_start = -1                    # of the backfill already on the wire
    prev_tx = None
    epoch, stale_below = 0, 0
    delivered = []                          # (clock, epoch, live, bf, bytes)
    for n, x in enumerate(xfers):
        if x is None:
            if epoch < len(resets):
                stale_below = resets[epoch][2]
            epoch += 1
            prev_tx = None
            continue
        name = "transfer %d" % n
        inv = pow(x.step, -1, 1 << 32)

        def ticks(a, b):
            return ((a - b) * inv) & MASK32

        nlive = nbf = nbytes = 0
        for rec in split_transfer(x, name, errors):
            nbytes += rec.length
            who = index.get(rec.offset)
            if who is None:
                errors.append("%s: a record that was never given (offset 0x%08X)"
                              % (name, rec.offset))
                continue
            kind, i = who
            cyc, raw = (live if kind == "live" else bf)[i]
            label = "%s: %s record %d" % (name, kind, i)
            if not rec.crc_ok:
                errors.append(label + ": bad CRC")
            if rec.raw[:12] + bytes(4) + rec.raw[16:] != raw:
                errors.append(label + ": differs from what was given")
            if ticks(rec.t_tx, rec.t_cap) >= 1 << 31:
                errors.append(label + ": t_tx 0x%08X earlier than t_cap" % rec.t_tx)
            if ticks(rec.t_tx, x.t0) > ticks(x.t1, x.t0):
                errors.append(label + ": t_tx 0x%08X outside its transfer" % rec.t_tx)
            if prev_tx is not None and prev_tx[1] == x.step \
                    and ticks(rec.t_tx, prev_tx[0]) >= 1 << 31:
                errors.append(label + ": t_tx goes backwards")
            prev_tx = (rec.t_tx, x.step)
            if i in got[kind]:
                errors.append(label + ": sent twice")
            elif i < last[kind]:
                errors.append(label + ": out of order")
            got[kind].add(i)
            last[kind] = max(last[kind], i)
            if kind == "live":
                nlive += 1
                if i < stale_below:
                    errors.append(label + ": held over a reset")
                if latest_bf_start > cyc + LIVE_FIRST_SLACK:
                    errors.append(label + ": backfill started after it was complete"
                                  " went ahead of it")
            else:
                nbf += 1
                latest_bf_start = max(latest_bf_start, cyc)
        delivered.append((x.cyc, epoch, nlive, nbf, nbytes))

    if epoch != len(resets):
        errors.append("%d reset markers for %d reset lines" % (epoch, len(resets)))

    for i in sorted(got["live"] & dropped):
        errors.append("live record %d was sent and reported dropped" % i)
    excused = 0
    lost = set(range(len(live))) - got["live"] - dropped
    for _, lo, hi in resets:
        held = {i for i in lost if lo <= i < hi}
        if hi > lo and not held:
            errors.append("a reset mid-transfer lost nothing: the window is wrong")
        excused += len(held)
        lost -= held
    for i in sorted(lost):
        errors.append("live record %d neither sent nor reported dropped" % i)
    for i in sorted(set(range(len(bf))) - got["bf"]):
        errors.append("backfill record %d never sent" % i)

    for cyc, c_live, c_bf, c_drops, c_bytes, c_xfers in counts:
        ep = sum(1 for r in resets if r[0] < cyc)
        since = resets[ep - 1][0] if ep else -1
        mine = [d for d in delivered if d[1] == ep and d[0] <= cyc]
        want = (sum(d[2] for d in mine), sum(d[3] for d in mine),
                sum(1 for c, _ in drops if since < c <= cyc),
                sum(d[4] for d in mine), len(mine))
        have = (c_live, c_bf, c_drops, c_bytes, c_xfers)
        if have != want:
            errors.append("counters at clock %d are %s, the wire says %s"
                          % (cyc, have, want))
    if not counts:
        errors.append("no counter lines")
    if not delivered:
        errors.append("no transfers")

    stats = dict(live=len(live), sent=len(got["live"]), dropped=len(dropped),
                 lost_to_reset=excused, backfill=len(bf), xfers=len(delivered))
    return errors, stats


# ----------------------------------------------------------------------------
# selftest
# ----------------------------------------------------------------------------

def _rec(i, kind, plen=32, t_cap=1000):
    off = (0 if kind == "live" else 0x80000000) + i * 64
    return record.build(record.COMPRESSED, bytes((i * 7 + k) & 0xFF for k in range(plen)),
                        seq=i, t_cap=t_cap, n_ch=128, offset=off, flags=2)


def _sent(raw, t_tx):
    return raw[:12] + struct.pack("<I", t_tx) + raw[16:]


def _good():
    """A small clean run as editable Python structures."""
    live = [(100 + 10 * i, _rec(i, "live")) for i in range(6)]
    bf = [(50 + 30 * i, _rec(i, "bf")) for i in range(2)]
    # record 2 is dropped
    wire = [
        dict(t0=2000, t1=3000, tag=0, cyc=900, pad=0,
             recs=[_sent(bf[0][1], 2100), _sent(live[0][1], 2200), _sent(live[1][1], 2300)]),
        dict(t0=4000, t1=5000, tag=1, cyc=1500, pad=MAX_XFER - 2 * 60,
             recs=[_sent(live[3][1], 4100), _sent(bf[1][1], 4200)]),
        dict(t0=6000, t1=7000, tag=0, cyc=3000, pad=0, recs=[_sent(live[4][1], 6100)]),
        None,
    ]
    live.append((2500, _rec(6, "live")))
    wire.append(dict(t0=8000, t1=9000, tag=0, cyc=4000, pad=0,
                     recs=[_sent(live[6][1], 8100)]))
    # one reset; live record 5 was held when it struck
    drops = ["D 130 %08x 60" % (2 * 64),
             "C 1600 3 2 1 300 2",
             "C 3100 4 2 1 360 3",
             "R 3200 5 6",
             "C 4100 1 0 0 60 1"]
    return dict(live=live, bf=bf, wire=wire, drops=drops)


def _pack(run):
    def recs(entries):
        return b"".join(struct.pack("<II", c, len(r)) + r for c, r in entries)

    xfer = b""
    for x in run["wire"]:
        if x is None:
            xfer += struct.pack("<6I", MARKER, 0, 0, 1, 0, 3200)
            continue
        data = b"".join(x["recs"]) + x.get("fill", b"\x00") * x["pad"]
        xfer += struct.pack("<6I", len(data), x["t0"], x["t1"], 1, x["tag"], x["cyc"]) + data
    return recs(run["live"]), recs(run["bf"]), "\n".join(run["drops"]) + "\n", xfer


def _damages():
    def flip(run):
        r = bytearray(run["wire"][0]["recs"][1])
        r[30] ^= 1
        run["wire"][0]["recs"][1] = bytes(r)

    def resigned(run):
        r = bytearray(run["wire"][0]["recs"][1])
        r[30] ^= 1
        r[-4:] = struct.pack("<I", record.crc(bytes(r[:-4])))
        run["wire"][0]["recs"][1] = bytes(r)

    def t_tx(x, k, value):
        def damage(run):
            run["wire"][x]["recs"][k] = _sent(run["wire"][x]["recs"][k], value)
        return damage

    def swap(x, a, b):
        def damage(run):
            recs = run["wire"][x]["recs"]
            ta, tb = recs[a][12:16], recs[b][12:16]
            recs[a], recs[b] = (recs[b][:12] + ta + recs[b][16:],
                                recs[a][:12] + tb + recs[a][16:])
        return damage

    def bf_first(run):
        run["bf"][0] = (500, run["bf"][0][1])

    def missing_drop(run):
        del run["drops"][0]

    def drop_twice(run):
        run["drops"].insert(1, run["drops"][0])

    def drop_sent(run):
        run["drops"].insert(1, "D 140 %08x 60" % 64)

    def drop_length(run):
        run["drops"][0] = run["drops"][0][:-2] + "64"

    def nonzero_pad(run):
        run["wire"][1]["fill"] = b"\xff"

    def pad_not_fixed(run):
        run["wire"][0]["pad"] = 8

    def fixed_short(run):
        run["wire"][0]["tag"] = 1

    def split(run):
        head = run["wire"][0]["recs"].pop()
        run["wire"][0]["recs"].append(head[:32])
        run["wire"][1]["recs"].insert(0, head[32:])

    def twice(run):
        run["wire"][1]["recs"].append(_sent(run["live"][3][1], 4300))

    def lost_bf(run):
        del run["wire"][1]["recs"][1]

    def counter(run):
        run["drops"][1] = "C 1600 3 2 1 304 2"

    def stale(run):
        run["wire"][4]["recs"].insert(0, _sent(run["live"][5][1], 8050))

    def too_long(run):
        run["wire"][1]["pad"] += 4

    return [
        ("flipped payload byte", flip), ("payload changed and re-signed", resigned),
        ("t_tx left zero", t_tx(0, 2, 0)), ("t_tx after its transfer", t_tx(0, 2, 3001)),
        ("t_tx before its transfer", t_tx(0, 1, 1999)), ("t_tx goes backwards", t_tx(0, 2, 2150)),
        ("live out of order", swap(0, 1, 2)), ("backfill ahead of a waiting live", bf_first),
        ("drop not reported", missing_drop), ("drop reported twice", drop_twice),
        ("sent and dropped", drop_sent), ("drop with wrong length", drop_length),
        ("padding of 0xFF", nonzero_pad), ("padding when not fixed", pad_not_fixed),
        ("fixed but short", fixed_short), ("record split", split), ("record sent twice", twice),
        ("backfill lost", lost_bf), ("wrong counter", counter), ("record survives reset", stale),
        ("longer than 1420", too_long),
    ]


def selftest():
    failures = []
    errors, _ = check(*_pack(_good()))
    print("  %s  the undamaged run" % ("pass" if not errors else "FAIL"))
    if errors:
        failures.append("clean")
        print("\n".join(errors))
    cases = _damages()
    for name, damage in cases:
        run = _good()
        damage(run)
        errors, _ = check(*_pack(run))
        print("  %s  %s" % ("pass" if errors else "FAIL", name))
        if not errors:
            failures.append(name)
    if failures:
        print("SELFTEST FAILED: %d of %d cases" % (len(failures), len(cases) + 1))
        return 1
    print("SELFTEST PASSED (%d cases)" % (len(cases) + 1))
    return 0


def main(argv):
    if argv == ["selftest"]:
        return selftest()
    if len(argv) != 2 or argv[0] != "check":
        print(__doc__, file=sys.stderr)
        return 2
    try:
        parts = []
        for ext in (".live", ".bf", ".drop", ".xfer"):
            with open(argv[1] + ext, "rb") as handle:
                parts.append(handle.read())
    except OSError as exc:
        print("check_link.py: %s" % exc, file=sys.stderr)
        return 2
    errors, stats = check(parts[0], parts[1], parts[2].decode("ascii"), parts[3])
    print(", ".join("%s %d" % kv for kv in stats.items()))
    for line in errors[:20]:
        print("ERROR " + line)
    print("%d errors" % len(errors))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
