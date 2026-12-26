#!/usr/bin/env python3
"""Build and parse the messages the ESP sends to the FPGA (DESIGN.md section 8).

The reference for the firmware author. Standard library only.

    backchan.py build ack OFF | range FROM TO | time UNIX_S MS | link STATE
    backchan.py parse HEX...        print the messages and the counts
    backchan.py selftest

Line: UART from the ESP on sdio_d[1], 115200 baud 8N1, idle high.

Frame, 5 to 21 bytes:

    byte        field
    0           C3
    1           type
    2           length N, 0 to 16
    3 .. 2+N    payload, multi-byte fields little-endian
    3+N, 4+N    CRC, low byte first

    type   N   payload                  meaning
    01     4   off u32                  ACK: everything below off reached the PC
    02     8   from u32, to u32         RANGE: send these offsets again
    03     6   unix_s u32, ms u16       TIME: wall-clock time now
    04     1   state u8                 LINK: 0 = wireless down, 1 = up
    other  any 0 to 16                  unknown: CRC checked, counted, skipped

CRC: CRC-16/CCITT-FALSE over bytes 1 to 2+N. Polynomial 1021, start FFFF, most
significant bit first, no reflection, no final XOR. "123456789" gives 29B1.

Rules for the sender:

  * Send a frame without pauses (20 ms of idle line inside a frame drops it).
  * If a frame is broken off, leave the line idle for at least one character.
  * Keep the pin high while the UART takes it over.
  * Read the clock just before a TIME frame, with the transmitter idle: the
    FPGA stamps the arrival of the frame's first byte (82.5 us after its start
    edge).
  * Repeat RANGE, TIME and LINK messages that matter: the FPGA sends no answer.

The FPGA acts on nothing before the CRC is checked. After an error it reads
again from the byte after the failed frame's C3, so a bad frame does not
swallow the good one behind it.
"""

import argparse
import binascii
import random
import struct
import sys

SYNC = 0xC3
ACK, RANGE, TIME, LINK = 1, 2, 3, 4
NAMES = {ACK: "ACK", RANGE: "RANGE", TIME: "TIME", LINK: "LINK"}
LENGTHS = {ACK: 4, RANGE: 8, TIME: 6, LINK: 1}
MAX_PAYLOAD = 16

_BYTE, _BAD, _GAP = 0, 1, 2


def crc16(data, crc=0xFFFF):
    """CRC-16/CCITT-FALSE, bit by bit."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def frame(type, payload):
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload of %d bytes, at most %d" % (len(payload), MAX_PAYLOAD))
    if not 0 <= type <= 255:
        raise ValueError("type %r is not a byte" % (type,))
    body = bytes([type, len(payload)]) + payload
    return bytes([SYNC]) + body + struct.pack("<H", crc16(body))


def ack(off):
    return frame(ACK, struct.pack("<I", off))


def range_msg(start, end):
    return frame(RANGE, struct.pack("<II", start, end))


def time_msg(unix_s, ms):
    return frame(TIME, struct.pack("<IH", unix_s, ms))


def link(state):
    return frame(LINK, struct.pack("<B", state))


class Parser:
    """The FPGA's parser: same rescan and counting rules.

    feed() takes good bytes, bad() stands for a byte with a low stop bit and
    gap() for 20 ms of idle line. Each returns the known messages now complete,
    as (type, payload). One damaged frame followed by a good one or a gap
    counts one error.
    """

    def __init__(self):
        self.good = 0
        self.unknown = 0
        self.err_crc = 0
        self.err_frame = 0
        self._buf = []          # (kind, byte) from the start of the current try
        self._quiet = 0         # further start positions that are not counted

    def feed(self, data):
        out = []
        for byte in bytes(data):
            out += self._add(_BYTE, byte)
        return out

    def gap(self):
        return self._add(_GAP, 0)

    def bad(self):
        return self._add(_BAD, 0)

    def _fail(self, attr, quiet):
        del self._buf[0]
        if self._quiet:
            self._quiet -= 1
        else:
            setattr(self, attr, getattr(self, attr) + 1)
            self._quiet = quiet

    def _add(self, kind, byte):
        self._buf.append((kind, byte))
        out = []
        while self._buf:
            kind, byte = self._buf[0]
            if kind == _GAP:
                del self._buf[0]
                self._quiet = 0
            elif kind != _BYTE or byte != SYNC:
                self._fail("err_frame", 20)
            elif not self._try(out):
                break
        return out

    def _try(self, out):
        """Judge the try at the head of the buffer. False: more is needed."""
        buf = self._buf
        rtype = length = None
        for idx in range(1, len(buf)):
            kind, byte = buf[idx]
            if kind != _BYTE:
                self._fail("err_frame", 20)
                return True
            if idx == 1:
                rtype = byte
            elif idx == 2:
                length = byte
                if length > MAX_PAYLOAD or LENGTHS.get(rtype, length) != length:
                    self._fail("err_frame", 20)
                    return True
            elif idx == 4 + length:
                body = bytes(b for _, b in buf[1:3 + length])
                if crc16(body) != buf[3 + length][1] | (byte << 8):
                    self._fail("err_crc", 4 + length if rtype in LENGTHS else 20)
                    return True
                del buf[:idx + 1]
                self._quiet = 0
                if rtype in LENGTHS:
                    self.good += 1
                    out.append((rtype, body[2:]))
                else:
                    self.unknown += 1
                return True
        return False


# ---------------------------------------------------------------- selftest ----

REFERENCE = (
    ("ACK 12345678", "C3 01 04 78 56 34 12 4C 12", ack(0x12345678)),
    ("ACK C3C3C3C3", "C3 01 04 C3 C3 C3 C3 41 3F", ack(0xC3C3C3C3)),
    ("RANGE", "C3 02 08 EF CD AB 89 67 45 23 01 B8 36", range_msg(0x89ABCDEF, 0x01234567)),
    ("TIME", "C3 03 06 80 1C 4F 6A E7 03 A1 5C", time_msg(0x6A4F1C80, 999)),
    ("LINK 0", "C3 04 01 00 6D 23", link(0)),
    ("LINK 1", "C3 04 01 01 4C 33", link(1)),
    ("type 7F", "C3 7F 00 68 05", frame(0x7F, b"")),
    ("type 05", "C3 05 10 00 01 02 03 04 05 06 07 08 09 0A 0B 0C 0D 0E 0F 01 0A",
     frame(0x05, bytes(range(16)))),
)


def _run(*steps):
    """Feed bytes, "gap" and "bad" to a new parser."""
    p = Parser()
    out = []
    for step in steps:
        if step == "gap":
            out += p.gap()
        elif step == "bad":
            out += p.bad()
        else:
            out += p.feed(step)
    return p, out


def selftest():
    failed = []

    def case(name, ok):
        print("%s  %s" % ("pass" if ok else "FAIL", name))
        if not ok:
            failed.append(name)

    rng = random.Random(1)
    ok = crc16(b"123456789") == 0x29B1
    for _ in range(200):
        data = bytes(rng.randrange(256) for _ in range(rng.randrange(41)))
        ok = ok and crc16(data) == binascii.crc_hqx(data, 0xFFFF)
    case("1 crc16: check value and 200 strings against binascii", ok)

    ok = True
    for name, text, built in REFERENCE:
        want = bytes.fromhex(text)
        p, out = _run(want, "gap")
        known = want[1] in LENGTHS
        ok = ok and built == want and p.err_crc == 0 and p.err_frame == 0
        ok = ok and out == ([(want[1], want[3:-2])] if known else [])
        ok = ok and (p.good, p.unknown) == ((1, 0) if known else (0, 1))
    case("2 reference frames built and parsed", ok)

    after = ack(0x0BADF00D)
    only_ack = [(ACK, after[3:-2])]

    def one_error(data):
        p, out = _run(data, after, "gap")
        return out == only_ack and p.unknown == 0 and p.err_crc + p.err_frame == 1

    ok = True
    for name, text, built in REFERENCE:
        for i in range(len(built)):
            for x in range(1, 256):
                damaged = bytearray(built)
                damaged[i] ^= x
                if not one_error(bytes(damaged)):
                    print("      %s byte %d xor %02X" % (name, i, x))
                    ok = False
    case("3 every single-byte change: only the next ACK, one error", ok)

    ok = True
    for name, text, built in REFERENCE:
        for n in range(1, len(built)):
            if not one_error(built[:n]):
                print("      %s cut after %d" % (name, n))
                ok = False
    case("4 every truncation: only the next ACK, one error", ok)

    p = Parser()
    early = p.feed(bytes([SYNC, 0x05, 0x10])) + p.feed(after)
    late = p.gap()
    case("5 false start: the ACK comes with the gap",
         early == [] and late == only_ack and (p.err_crc, p.err_frame) == (0, 1))

    damaged = bytearray(ack(0x04030201))
    damaged[4] ^= 0x10
    p, out = _run(bytes(damaged), bytes(damaged), "gap")
    case("6a two damaged frames: err_crc 2", out == [] and (p.err_crc, p.err_frame) == (2, 0))
    wrong = frame(LINK, b"\x01\x01")
    p, out = _run(wrong, link(1), wrong, "gap")
    case("6b bad, good, bad: err_frame 2",
         out == [(LINK, b"\x01")] and (p.err_crc, p.err_frame) == (0, 2))
    p, out = _run(b"\x55", "gap", b"\x55", "gap")
    case("6c two stray bytes apart: err_frame 2",
         out == [] and (p.err_crc, p.err_frame) == (0, 2))

    whole = link(1)
    p, out = _run(whole[:3], "bad", whole[4:], "gap")
    case("7 bad() inside a frame: one err_frame, no message",
         out == [] and (p.err_crc, p.err_frame) == (0, 1))

    try:
        frame(5, bytes(17))
        case("8 oversized payload refused", False)
    except ValueError:
        case("8 oversized payload refused", True)

    print("selftest: %s" % ("FAIL" if failed else "all passed"))
    return 1 if failed else 0


# ---------------------------------------------------------------- commands ----

_BUILDERS = {"ack": (ack, 1), "range": (range_msg, 2), "time": (time_msg, 2), "link": (link, 1)}


def _hex(data):
    return " ".join("%02X" % b for b in data)


def main(argv=None):
    parser = argparse.ArgumentParser(prog="backchan.py", description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    cmd = sub.add_parser("build", help="print a frame in hex")
    cmd.add_argument("kind", choices=sorted(_BUILDERS))
    cmd.add_argument("values", nargs="+", type=lambda s: int(s, 0))
    cmd = sub.add_parser("parse", help="parse bytes given in hex")
    cmd.add_argument("hex", nargs="+")
    sub.add_parser("selftest", help="check the builder and the parser")
    args = parser.parse_args(argv)

    if args.command == "selftest":
        return selftest()

    if args.command == "build":
        build, count = _BUILDERS[args.kind]
        if len(args.values) != count:
            parser.error("%s takes %d value(s)" % (args.kind, count))
        try:
            print(_hex(build(*args.values)))
        except (ValueError, struct.error) as exc:
            parser.error(str(exc))
        return 0

    try:
        data = bytes.fromhex(" ".join(args.hex))
    except ValueError as exc:
        parser.error(str(exc))
    p = Parser()
    for rtype, payload in p.feed(data) + p.gap():
        print("%-5s %s" % (NAMES[rtype], _hex(payload)))
    print("good %d  unknown %d  err_crc %d  err_frame %d"
          % (p.good, p.unknown, p.err_crc, p.err_frame))
    return 1 if p.err_crc or p.err_frame else 0


if __name__ == "__main__":
    sys.exit(main())
