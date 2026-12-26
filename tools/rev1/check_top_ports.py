#!/usr/bin/env python3
"""Compare a Rev1 board top's port list with the board pin map.

Every bit of every port must appear once in the `port` column of
hdemg_rev1_pinmap.csv, and nothing else may. The pin map has no directions, so
those are compared with the pin-check top, apart from the few ports the real
top narrows (--names-only skips this). Exit 0 on a match, 1 on any difference,
2 when a file cannot be read or parsed. Standard library only.
"""

import argparse
import csv
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MIN_ROWS = 100
REFERENCE = "fpga/boards/hdemg_rev1_pincheck_top.sv"
# Ports that are inout on the pin-check top and one-way on the real one.
NARROWED = {"qspi_cs_n": "output", "esp_ready": "input", "sdio_d": "input"}

ITEM = re.compile(
    r"^(?:(input|output|inout)\b)?\s*(?:(wire|logic|reg)\b)?\s*"
    r"(?:\[\s*(\d+)\s*:\s*(\d+)\s*\])?\s*([A-Za-z_]\w*)$"
)


class ParseError(Exception):
    pass


def bracket_group(text, pos):
    """text[pos] is '('. Return (inside, position after the matching ')')."""
    depth = 0
    for i in range(pos, len(text)):
        if text[i] == "(":
            depth += 1
        elif text[i] == ")":
            depth -= 1
            if depth == 0:
                return text[pos + 1:i], i + 1
    raise ParseError("unbalanced brackets")


def split_top(text):
    items, depth, start = [], 0, 0
    for i, c in enumerate(text):
        if c in "([{":
            depth += 1
        elif c in ")]}":
            depth -= 1
        elif c == "," and depth == 0:
            items.append(text[start:i])
            start = i + 1
    items.append(text[start:])
    return [s.strip() for s in items]


def skip_space(text, pos):
    while pos < len(text) and text[pos].isspace():
        pos += 1
    return pos


def parse_ports(source, module):
    """Return a list of (name, direction, range or None)."""
    text = re.sub(r"//[^\n]*|/\*.*?\*/", " ", source, flags=re.S)
    m = re.search(r"\bmodule\s+" + re.escape(module) + r"\b", text)
    if not m:
        raise ParseError("module %s not found" % module)
    pos = skip_space(text, m.end())
    if text.startswith("#", pos):
        pos = skip_space(text, pos + 1)
        if not text.startswith("(", pos):
            raise ParseError("expected ( after #")
        _, pos = bracket_group(text, pos)
        pos = skip_space(text, pos)
    if not text.startswith("(", pos):
        raise ParseError("no port list")
    body, _ = bracket_group(text, pos)

    ports = []
    for item in split_top(body):
        m = ITEM.match(item)
        if not m:
            raise ParseError("cannot parse port: %r" % item)
        direction, kind, hi, lo, name = m.groups()
        rng = None if hi is None else (int(hi), int(lo))
        if direction is None:
            if kind is not None or rng is not None or not ports:
                raise ParseError("port without a direction: %r" % item)
            _, direction, rng = ports[-1]
        ports.append((name, direction, rng))
    return ports


def bits(name, rng):
    if rng is None:
        return [name]
    lo, hi = sorted(rng)
    return ["%s[%d]" % (name, i) for i in range(lo, hi + 1)]


def read_pinmap(path):
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None or "port" not in reader.fieldnames:
            raise ParseError("pin map has no 'port' column")
        names = [row["port"].strip() for row in reader
                 if (row["port"] or "").strip()]
    if len(names) < MIN_ROWS:
        raise ParseError("pin map has only %d rows with a port" % len(names))
    return names


def repeated(names):
    seen, twice = set(), []
    for n in names:
        if n in seen:
            twice.append(n)
        seen.add(n)
    return twice


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--top", default="fpga/boards/hdemg_rev1_top.sv")
    ap.add_argument("--module")
    ap.add_argument("--pinmap", default="fpga/boards/hdemg_rev1_pinmap.csv")
    ap.add_argument("--names-only", action="store_true")
    args = ap.parse_args()

    top = ROOT / args.top
    module = args.module or top.stem
    try:
        ports = parse_ports(top.read_text(), module)
        pins = read_pinmap(ROOT / args.pinmap)
        reference = []
        if not args.names_only:
            ref = ROOT / REFERENCE
            reference = parse_ports(ref.read_text(), ref.stem)
    except (OSError, UnicodeError, csv.Error, ParseError) as e:
        print("check_top_ports: error: %s" % e)
        return 2

    have = [b for name, _, rng in ports for b in bits(name, rng)]
    bad = []
    bad += ["missing from the top: " + n for n in sorted(set(pins) - set(have))]
    bad += ["not in the pin map: " + n for n in sorted(set(have) - set(pins))]
    bad += ["repeated in the top: " + n for n in repeated(have)]
    bad += ["repeated in the pin map: " + n for n in repeated(pins)]

    if not args.names_only:
        direction = {name: d for name, d, _ in ports}
        for n, d, _ in reference:
            wanted = NARROWED.get(n, d)
            if n in direction and direction[n] != wanted:
                bad.append("%s is %s, must be %s" % (n, direction[n], wanted))

    if bad:
        for line in bad:
            print("check_top_ports: " + line)
        return 1
    print("check_top_ports: %d pins, %d ports, match" % (len(have), len(ports)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
