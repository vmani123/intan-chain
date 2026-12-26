#!/usr/bin/env python3
"""Judge the TIME and STATUS records of tb_rev1_stream_ctrl.

    check_stream_ctrl.py BIN LST     BIN: every byte of the record stream
    check_stream_ctrl.py selftest    damage a good set, expect each caught

LST is written by the testbench from its own signals, numbers in hex:

    T <t_cap> <unix_s> <ms> <emg_seq>
    S <t_cap> <ack_off> <oldest_off> <live_drops> <ring_drops>
      <backfill_lost> <sd_sector> <state> <emg_overruns>          (one line)
    G <period>          from here on, S records are this far apart; 0 = not checked
    E <number of T> <number of S>

Standard library only.
"""

import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import record  # noqa: E402

MASK32 = 0xFFFFFFFF
T_FIELDS = ("unix_s", "ms", "emg_seq")
S_FIELDS = ("ack_off", "oldest_off", "live_drops", "ring_drops", "backfill_lost",
            "sd_sector", "state", "emg_overruns")
MIN_T, MIN_S = 5, 25


def parse_list(text):
    """(T lines, S lines, the E line or None, list of faults). An S line
    carries the G period in force when it was written."""
    times, stats, end, faults = [], [], None, []
    period = 0
    for n, line in enumerate(text.splitlines(), 1):
        f = line.split()
        if not f:
            continue
        try:
            nums = [int(x, 16) for x in f[1:]]
        except ValueError:
            faults.append("list line %d is malformed" % n)
            continue
        if f[0] == "T" and len(nums) == 4:
            times.append(nums)
        elif f[0] == "S" and len(nums) == 9:
            stats.append((nums, period))
        elif f[0] == "G" and len(nums) == 1:
            period = nums[0]
            # the first S record after a G is only the reference
            stats.append((None, period))
        elif f[0] == "E" and len(nums) == 2:
            end = nums
        else:
            faults.append("list line %d is malformed" % n)
    return times, stats, end, faults


def judge(buf, text):
    records, errors = record.check(buf, first_offset=0, first_seq=0, t_tx_zero=True)
    faults = ["record check: %s" % message for _, _, message in errors[:20]]
    times, stats, end, more = parse_list(text)
    faults += more

    want_s, spacing = [], []
    fresh = True
    for nums, period in stats:
        if nums is None:
            fresh = True
            continue
        want_s.append(nums)
        spacing.append(0 if fresh else period)
        fresh = False

    n_emg = n_t = n_s = 0
    last_emg_seq = 0
    last_tcap = None
    for i, rec in enumerate(records):
        if rec.type in (record.RAW16, record.COMPRESSED):
            n_emg += 1
            continue
        if rec.type not in (record.TIME, record.STATUS):
            continue
        is_time = rec.type == record.TIME
        where = "%s record %d" % ("TIME" if is_time else "STATUS", n_t if is_time else n_s)
        if rec.flags:
            faults.append("%s: flags %02X" % (where, rec.flags))
        if rec.n_ch:
            faults.append("%s: n_ch %d" % (where, rec.n_ch))
        size = 12 if is_time else 32
        good_len = rec.payload_len == size
        if not good_len:
            faults.append("%s: payload_len %d" % (where, rec.payload_len))
        if is_time:
            want = times[n_t] if n_t < len(times) else None
            n_t += 1
            if not good_len:
                continue
            unix_s, ms, zero, emg_seq = struct.unpack("<IHHI", rec.payload)
            if zero:
                faults.append("%s: bytes 6 and 7 are not zero" % where)
            if emg_seq > n_emg:
                faults.append("%s: emg_seq %d with only %d EMG records before it"
                              % (where, emg_seq, n_emg))
            if emg_seq < last_emg_seq:
                faults.append("%s: emg_seq went back" % where)
            last_emg_seq = emg_seq
            if want is not None:
                got = (rec.t_cap, unix_s, ms, emg_seq)
                for name, have, exp in zip(("t_cap",) + T_FIELDS, got, want):
                    if have != exp:
                        faults.append("%s: %s is %X, expected %X" % (where, name, have, exp))
        else:
            want = want_s[n_s] if n_s < len(want_s) else None
            period = spacing[n_s] if n_s < len(spacing) else 0
            n_s += 1
            if period and last_tcap is not None:
                gap = (rec.t_cap - last_tcap) & MASK32
                if gap != period:
                    faults.append("%s: %d ticks after the one before, expected %d"
                                  % (where, gap, period))
            last_tcap = rec.t_cap
            if not good_len:
                continue
            got = (rec.t_cap,) + struct.unpack("<8I", rec.payload)
            if want is not None:
                for name, have, exp in zip(("t_cap",) + S_FIELDS, got, want):
                    if have != exp:
                        faults.append("%s: %s is %08X, expected %08X" % (where, name, have, exp))

    if n_t != len(times):
        faults.append("%d TIME records, %d T lines" % (n_t, len(times)))
    if n_s != len(want_s):
        faults.append("%d STATUS records, %d S lines" % (n_s, len(want_s)))
    if end is None:
        faults.append("no E line")
    elif end != [n_t, n_s]:
        faults.append("E line says %d T and %d S, the file has %d and %d"
                      % (end[0], end[1], n_t, n_s))
    if n_t < MIN_T or n_s < MIN_S:
        faults.append("too few records: %d TIME, %d STATUS" % (n_t, n_s))
    return faults, n_t, n_s


# ----------------------------------------------------------------------------
# selftest
# ----------------------------------------------------------------------------

def _plan():
    """A good run: one entry per record, [type, t_cap, fields]."""
    plan, emg = [], 0
    for i in range(30):
        plan.append([record.RAW16, 100 + i, None])
        emg += 1
        if i % 5 == 0:
            plan.append([record.TIME, 0x1000 + i, [0x65000000 + i, 100 + i, emg]])
        plan.append([record.STATUS, (0xFFFFF000 + 3000 * i) & MASK32,
                     [(0x01010101 * (k + 1) + i) & MASK32 for k in range(8)]])
    return plan


def _render(plan, edit=None):
    """Bytes and list text. edit(index, type, t_cap, payload) may change a record."""
    out, lines, offset = [], ["G bb8"], 0
    seqs = {record.RAW16: 0, record.TIME: 0, record.STATUS: 0}
    n_t = n_s = 0
    for i, (rtype, t_cap, fields) in enumerate(plan):
        if rtype == record.RAW16:
            payload, n_ch = bytes(8), 4
        elif rtype == record.TIME:
            payload, n_ch = struct.pack("<IHHI", fields[0], fields[1], 0, fields[2]), 0
            lines.append("T %x %x %x %x" % (t_cap, fields[0], fields[1], fields[2]))
            n_t += 1
        else:
            payload, n_ch = struct.pack("<8I", *fields), 0
            lines.append("S %x %s" % (t_cap, " ".join("%x" % v for v in fields)))
            n_s += 1
        extra = {}
        if edit is not None:
            t_cap, payload, extra = edit(i, rtype, t_cap, payload)
        raw = record.build(rtype, payload, seq=seqs[rtype], t_cap=t_cap, offset=offset,
                           n_ch=extra.get("n_ch", n_ch), flags=extra.get("flags", 0))
        seqs[rtype] += 1
        out.append(raw)
        offset = (offset + len(raw)) & MASK32
    lines.append("G 0")
    lines.append("E %x %x" % (n_t, n_s))
    return b"".join(out), "\n".join(lines) + "\n"


def selftest():
    failed = []
    plan = _plan()
    good_bin, good_lst = _render(plan)

    def case(name, buf, lst, needle):
        faults = judge(buf, lst)[0]
        if needle is None:
            ok = not faults
        else:
            ok = any(needle in f for f in faults)
        print("  %s  %s" % ("pass" if ok else "FAIL", name))
        if not ok:
            for f in faults[:5]:
                print("        " + f)
            failed.append(name)

    case("good set", good_bin, good_lst, None)

    def target(rtype, k):
        return [i for i, p in enumerate(plan) if p[0] == rtype][k]

    def damaged(rtype, k, change):
        at = target(rtype, k)

        def edit(i, t, t_cap, payload):
            if i != at:
                return t_cap, payload, {}
            return change(t_cap, payload)

        return _render(plan, edit)[0]

    def flip(at):
        def change(t_cap, payload):
            p = bytearray(payload)
            p[at] ^= 1
            return t_cap, bytes(p), {}
        return change

    for name, at in (("unix_s", 0), ("ms", 4), ("emg_seq", 8)):
        case("TIME " + name, damaged(record.TIME, 2, flip(at)), good_lst, name)
    case("TIME padding not zero", damaged(record.TIME, 2, flip(6)), good_lst, "bytes 6 and 7")
    for k, name in enumerate(S_FIELDS):
        case("STATUS " + name, damaged(record.STATUS, 7, flip(4 * k)), good_lst, name)
    for rtype, label in ((record.TIME, "TIME"), (record.STATUS, "STATUS")):
        case(label + " t_cap", damaged(rtype, 3, lambda t, p: (t + 1, p, {})), good_lst, "t_cap")
        case(label + " flags", damaged(rtype, 3, lambda t, p: (t, p, {"flags": 1})),
             good_lst, "flags")
        case(label + " n_ch", damaged(rtype, 3, lambda t, p: (t, p, {"n_ch": 1})),
             good_lst, "n_ch")
    case("payload of 28 bytes", damaged(record.STATUS, 7, lambda t, p: (t, p[:28], {})),
         good_lst, "payload_len 28")

    def without(rtype, k):
        at = target(rtype, k)
        return _render(plan[:at] + plan[at + 1:])[0]

    def doubled(rtype, k):
        at = target(rtype, k)
        return _render(plan[:at + 1] + plan[at:])[0]

    case("missing TIME record", without(record.TIME, 2), good_lst, "TIME records")
    case("missing STATUS record", without(record.STATUS, 29), good_lst, "STATUS records")
    case("extra TIME record", doubled(record.TIME, 5), good_lst, "TIME records")
    case("extra STATUS record", doubled(record.STATUS, 29), good_lst, "STATUS records")

    spaced = [list(p) for p in plan]
    at = target(record.STATUS, 9)
    spaced[at][1] = (spaced[at][1] + 1) & MASK32
    case("wrong spacing", *_render(spaced), "ticks after")

    early = [list(p) for p in plan]
    early[target(record.TIME, 0)][2] = [1, 2, 99]
    case("emg_seq ahead of the file", *_render(early), "EMG records before")

    case("no E line", good_bin, "\n".join(good_lst.splitlines()[:-1]), "no E line")
    case("a CRC broken", good_bin[:-1] + bytes([good_bin[-1] ^ 1]), good_lst, "record check")

    if failed:
        print("SELFTEST FAILED: %d cases" % len(failed))
        return 1
    print("SELFTEST PASSED")
    return 0


def main(argv):
    if argv == ["selftest"]:
        return selftest()
    if len(argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    with open(argv[0], "rb") as handle:
        buf = handle.read()
    with open(argv[1], "r", encoding="ascii") as handle:
        text = handle.read()
    faults, n_t, n_s = judge(buf, text)
    for fault in faults[:30]:
        print("ERROR " + fault)
    print("%d TIME and %d STATUS records, %d errors" % (n_t, n_s, len(faults)))
    return 1 if faults else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
