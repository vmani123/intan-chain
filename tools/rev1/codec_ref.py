#!/usr/bin/env python3
"""Reference encoder and decoder of the Rev1 codec (docs/rev1/CODEC.md).

Standard library only. Section numbers below are those of CODEC.md. It is
written to be read next to that page, not to be fast.

As a module:

    State, encode_sample, decode_sample    one sample, given the state
    StreamEncoder, StreamDecoder, Record   keyframes, raw fallback, lost records
    in_order                               sort and de-duplicate records by offset

As a command:

    codec_ref.py selftest            check the codec on made-up data
    codec_ref.py vectors             rewrite fpga/sim/vectors/rev1/
    codec_ref.py vectors --check     fail if those files differ

All functions accept any number of channels, so that the 4-channel worked
example of section 8 can be run. Records and vectors always use 128.
"""

import argparse
import os
import sys
from collections import namedtuple

NCH = 128
RAW16 = 0
COMPRESSED = 2
F_CODEC = 2
F_KEYFRAME = 4
MAX_CODED = 252                 # longest COMPRESSED payload
MIN_CODED = NCH // 8            # shortest: 128 codes of 1 bit
RAW_BYTES = 2 * NCH
RAW_RECORD = 28 + RAW_BYTES     # bytes of a raw EMG record in the stream
QMAX = 12                       # this many zeros mean "escape"
A_INIT = 1024
COST_INIT = (64, 64, 0, 64)
KEY_INTERVAL_RESET = 256
KEY_INTERVAL_MAX = 0xFFFF       # key_interval and count are 16 bits
MASK32 = 0xFFFFFFFF

# `offset` is the record's stream offset (DESIGN.md section 3).
Record = namedtuple("Record", "seq type flags payload offset n_ch",
                    defaults=(0, NCH))


def record_length(payload_len):
    """Bytes a record takes in the stream: header, padded payload, CRC."""
    return 28 + (payload_len + 3) // 4 * 4


class Damaged(ValueError):
    """A payload that the coder cannot have made."""


# ------------------------------------------------------------------ arithmetic

def clamp16(v):
    return -32768 if v < -32768 else 32767 if v > 32767 else v


def wrap16(v):
    return ((v + 0x8000) & 0xFFFF) - 0x8000


def fold(e):
    """Signed error to unsigned: 0, -1, 1, -2 give 0, 1, 2, 3."""
    return 2 * e if e >= 0 else -2 * e - 1


def unfold(u):
    return -((u + 1) >> 1) if u & 1 else u >> 1


def rice_k(a):
    return (a >> 5).bit_length()


def code_for(a, u):
    """Section 3 step 5: (value, length) of the code of u when the state is a.

    The leading zeros of the code are the zero top bits of `value`.
    """
    k = rice_k(a)
    q = u >> k
    if q >= QMAX:
        return u, QMAX + 16
    return (1 << k) | (u & ((1 << k) - 1)), q + 1 + k


# ----------------------------------------------------------------------- state

class Channel:
    """The state of one channel (section 2)."""

    __slots__ = ("x1", "a", "cost")

    def __init__(self, x1=0):
        self.x1 = x1
        self.a = A_INIT
        self.cost = list(COST_INIT)


class State:
    """The state of all channels. Unusable until a keyframe has set it."""

    def __init__(self):
        self.ch = []

    def keyframe(self, sample):
        self.ch = [Channel(x) for x in sample]

    def dump(self):
        return [(c.x1, c.a) + tuple(c.cost) for c in self.ch]


def _predict(ch, left):
    """Steps 1 and 2: the four predictions and the one that is used."""
    gains = (0, left >> 1, (3 * left) >> 2, left)
    p = [clamp16(ch.x1 + g) for g in gains]
    best = min(range(4), key=ch.cost.__getitem__)       # lowest j on a tie
    return p, p[best]


def _update(ch, x, p, u):
    """Step 6. Returns `left` for the next channel."""
    ch.cost = [c + abs(x - pj) - (c >> 5) for c, pj in zip(ch.cost, p)]
    ch.a = ch.a + u - (ch.a >> 4)
    left = x - ch.x1
    ch.x1 = x
    return left


def _check_sample(sample, state=None):
    if state is not None and len(sample) != len(state.ch):
        raise ValueError("sample has %d channels, the state has %d"
                         % (len(sample), len(state.ch)))
    for x in sample:
        if not -32768 <= x <= 32767:
            raise ValueError("value %r is not a signed 16-bit number" % (x,))


# ------------------------------------------------------------------ one sample

def encode_sample(state, sample):
    """Section 3 on every channel. Returns (coded bytes, number of bits).

    The state moves on. The bytes are the whole coded form, which may be longer
    than MAX_CODED; the caller then sends the sample raw (section 5).
    """
    _check_sample(sample, state)
    acc = 0
    nbits = 0
    left = 0
    for ch, x in zip(state.ch, sample):
        p, pred = _predict(ch, left)
        u = fold(wrap16(x - pred))
        value, length = code_for(ch.a, u)
        acc = (acc << length) | value
        nbits += length
        left = _update(ch, x, p, u)
    nbytes = (nbits + 7) // 8
    return (acc << (8 * nbytes - nbits)).to_bytes(nbytes, "big"), nbits


def decode_sample(state, payload):
    """Section 6 step 3: one COMPRESSED payload to a list of values.

    The state moves on. On Damaged it is left part way and must not be used
    again before a keyframe.
    """
    total = 8 * len(payload)
    stream = int.from_bytes(payload, "big")
    pos = 0

    def take(n):
        nonlocal pos
        if pos + n > total:
            raise Damaged("ran out of bits at bit %d" % pos)
        pos += n
        return (stream >> (total - pos)) & ((1 << n) - 1)

    out = []
    left = 0
    for ch in state.ch:
        p, pred = _predict(ch, left)
        k = rice_k(ch.a)
        zeros = 0
        while zeros < QMAX and not take(1):
            zeros += 1
        u = take(16) if zeros == QMAX else (zeros << k) + take(k)
        if u > 0xFFFF:
            raise Damaged("u = %d is over 16 bits" % u)
        x = wrap16(pred + unfold(u))
        left = _update(ch, x, p, u)
        out.append(x)
    rest = total - pos
    if rest >= 8 or take(rest):
        raise Damaged("bits left over after the last channel")
    return out


def raw_payload(sample):
    return b"".join((x & 0xFFFF).to_bytes(2, "little") for x in sample)


def raw_values(payload):
    return [int.from_bytes(payload[i:i + 2], "little", signed=True)
            for i in range(0, len(payload), 2)]


# --------------------------------------------------------------------- streams

class StreamEncoder:
    """Section 5: which form each sample is sent in.

    One call of encode() is one sample: key_interval, the codec enable and the
    keyframe decision are read once and hold for the whole of it.
    """

    def __init__(self, key_interval=KEY_INTERVAL_RESET, codec_on=True):
        if not 0 <= key_interval <= KEY_INTERVAL_MAX:
            raise ValueError("key_interval is a 16-bit number")
        self.key_interval = key_interval
        self.codec_on = codec_on
        self.state = State()
        self.count = 0
        self.seq = 0
        self.offset = 0         # stream offset; only an FPGA reset clears it

    def set_codec(self, on):
        if on and not self.codec_on:
            self.count = 0
        self.codec_on = on

    def clear(self):
        """Clearing the counters: the next sample is a keyframe with seq 0.

        The stream offset runs on.
        """
        self.count = 0
        self.seq = 0

    def other_record(self, payload_len):
        """A record of another type (sensor, time, status) takes its place."""
        self.offset = (self.offset + record_length(payload_len)) & MASK32

    def _record(self, rtype, flags, payload):
        rec = Record(self.seq, rtype, flags, payload, self.offset)
        self.seq = (self.seq + 1) & MASK32
        self.offset = (self.offset + record_length(len(payload))) & MASK32
        return rec

    def encode(self, sample):
        if len(sample) != NCH:
            raise ValueError("a record holds %d channels" % NCH)
        _check_sample(sample)
        if not self.codec_on:
            return self._record(RAW16, 0, raw_payload(sample))
        if self.count == 0:
            self.state.keyframe(sample)
            rec = self._record(RAW16, F_CODEC | F_KEYFRAME, raw_payload(sample))
        else:
            coded, _ = encode_sample(self.state, sample)
            if len(coded) <= MAX_CODED:
                rec = self._record(COMPRESSED, F_CODEC, coded)
            else:
                rec = self._record(RAW16, F_CODEC, raw_payload(sample))
        self.count = 0 if self.count + 1 >= self.key_interval else self.count + 1
        return rec


class StreamDecoder:
    """Section 6. Records come in `offset` order without duplicates.

    Use one decoder for one stream. After an FPGA reset call reset(): offsets
    and seq start again, and the records do not always show it.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.state = State()
        self.valid = False
        self.last_seq = None
        self.next_offset = 0    # offset just after the last EMG record

    def push(self, rec):
        """Returns the 128 values, or None if they cannot be had."""
        if rec.type not in (RAW16, COMPRESSED):
            return None                             # not an EMG record

        # A record was lost if seq does not follow, and the stream may have
        # restarted if a whole raw record fits in the hole before this one.
        if (self.last_seq is None
                or rec.seq != (self.last_seq + 1) & MASK32
                or (rec.offset - self.next_offset) & MASK32 >= RAW_RECORD):
            self.valid = False
        self.last_seq = rec.seq
        self.next_offset = (rec.offset
                            + record_length(len(rec.payload))) & MASK32

        size = len(rec.payload)
        mode = rec.flags & (F_CODEC | F_KEYFRAME)
        if rec.n_ch == NCH and rec.type == RAW16 and size == RAW_BYTES:
            sample = raw_values(rec.payload)
            if not mode & F_CODEC:
                self.valid = False
            elif mode & F_KEYFRAME:
                self.state.keyframe(sample)
                self.valid = True
            elif self.valid:                        # fallback
                encode_sample(self.state, sample)
            return sample

        if (rec.n_ch == NCH and rec.type == COMPRESSED and mode == F_CODEC
                and MIN_CODED <= size <= MAX_CODED):
            if not self.valid:
                return None
            try:
                return decode_sample(self.state, rec.payload)
            except Damaged:
                pass
        self.valid = False                          # damaged
        return None


def in_order(records):
    """Sorts by stream offset and drops duplicates (same offset).

    The offset wraps at 2^32, so each record is placed relative to the one
    before it in the list: two neighbours in the list must be less than 2^31
    bytes apart. All records must come from one run of the FPGA since reset.
    """
    unique = {}
    place = 0
    last = None
    for rec in records:
        if last is not None:
            place += ((rec.offset - last + 0x80000000) & MASK32) - 0x80000000
        last = rec.offset
        unique[place] = rec
    return [unique[i] for i in sorted(unique)]


# ------------------------------------------------------------ made-up signals

class Rand:
    """xorshift32, so that the data does not depend on the Python version."""

    def __init__(self, seed):
        self.s = (seed & MASK32) or 1

    def word(self):
        s = self.s
        s ^= (s << 13) & MASK32
        s ^= s >> 17
        s ^= (s << 5) & MASK32
        self.s = s
        return s

    def noise(self, amp):
        """Triangular noise in -amp ... amp."""
        if amp <= 0:
            return 0
        a = (self.word() >> 8) % (amp + 1)
        b = (self.word() >> 8) % (amp + 1)
        return a + b - amp

    def full(self):
        return wrap16(self.word() >> 7)


def sig_zero(rng, n):
    return [[0] * NCH for _ in range(n)]


def sig_constant(rng, n):
    """Every channel holds its own value, the two extremes among them."""
    row = [rng.full() for _ in range(NCH)]
    row[0:4] = [32767, -32768, -1, 0]
    return [list(row) for _ in range(n)]


def sig_quiet(rng, n, amp=40, own=6):
    """Shared slow noise plus own noise. Channels 64-95 are inverted in turn."""
    out = []
    base = 0
    for _ in range(n):
        base = (base * 7) // 8 + rng.noise(amp)
        row = []
        for c in range(NCH):
            v = base + rng.noise(own)
            if 64 <= c < 96 and c & 1:
                v = -v
            row.append(clamp16(v + 8 * c - 500))
        out.append(row)
    return out


def sig_bursts(rng, n):
    """Quiet, with loud stretches of 6 samples on a block of channels."""
    out = sig_quiet(rng, n)
    for t, row in enumerate(out):
        if t % 12 >= 6:
            first = (t // 12) * 40 % NCH
            for c in range(first, first + 32):
                row[c % NCH] = clamp16(row[c % NCH] + rng.noise(3000))
    return out


def sig_steps(rng, n):
    """Full-scale steps: together, alternating, one channel at a time."""
    out = []
    for t in range(n):
        phase = (t // 4) % 4
        if phase == 0:
            row = [32767 if t & 1 else -32768] * NCH
        elif phase == 1:
            row = [32767 if (t + c) & 1 else -32768 for c in range(NCH)]
        elif phase == 2:
            row = [32767 if c == (13 * t) % NCH else 0 for c in range(NCH)]
        else:
            row = [32767 if c < 4 * t % NCH else -32768 for c in range(NCH)]
        out.append(row)
    return out


def sig_worst(rng, n):
    """Full 16-bit noise: cannot be made smaller, so it is sent raw."""
    return [[rng.full() for _ in range(NCH)] for _ in range(n)]


def sample_of_length(rng, state, last, want):
    """A sample near `last` whose coded form is exactly `want` bytes long.

    The state is not changed.
    """
    for amp in range(100, 20000, 7):
        for _ in range(8):
            row = [clamp16(x + rng.noise(amp)) for x in last]
            trial = State()
            for c in state.ch:
                copy = Channel(c.x1)
                copy.a, copy.cost = c.a, list(c.cost)
                trial.ch.append(copy)
            if len(encode_sample(trial, row)[0]) == want:
                return row
    raise RuntimeError("no sample of %d coded bytes found" % want)


def sig_alternate(rng, n):
    """Every channel jumps between the two ends at every sample.

    Which end a channel starts at is random, so for some channels the
    neighbour's step points the right way and for some the wrong way.
    """
    start = [rng.word() & 1 for _ in range(NCH)]
    return [[32767 if (t + s) & 1 else -32768 for s in start]
            for t in range(n)]


# -------------------------------------------------------------------- vectors

def _reached(done):
    """Runs the stream again and notes how far the state went."""
    state = State()
    count = 0
    seen = {"a coded payload using k = 15": False, "A >= 2^19": False,
            "cost >= 2^20": False}
    for row, restart, rec in done:
        if restart:
            count = 0
        if count == 0:
            state.keyframe(row)
        else:
            if rec.type == COMPRESSED and any(rice_k(c.a) == 15
                                              for c in state.ch):
                seen["a coded payload using k = 15"] = True
            encode_sample(state, row)
            if any(c.a >= 2 ** 19 for c in state.ch):
                seen["A >= 2^19"] = True
            if any(max(c.cost) >= 2 ** 20 for c in state.ch):
                seen["cost >= 2^20"] = True
        count = 0 if count + 1 >= VEC_KEY_INTERVAL else count + 1
    return seen

VEC_SEED = 0x52455631
VEC_KEY_INTERVAL = 64
VEC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       os.pardir, os.pardir, "fpga", "sim", "vectors", "rev1")


def build_vectors():
    """Returns ({file name: text}, list of (sample, restart, Record))."""
    rng = Rand(VEC_SEED)
    enc = StreamEncoder(VEC_KEY_INTERVAL)
    done = []

    def feed(rows, restart=False):
        for i, row in enumerate(rows):
            first = restart and i == 0
            if first:
                enc.clear()
            done.append((row, first, enc.encode(row)))

    feed(sig_zero(rng, 64))                     # a whole key interval
    feed(sig_quiet(rng, 56))
    feed(sig_bursts(rng, 48))
    feed(sig_constant(rng, 8), restart=True)    # restart between keyframes
    feed(sig_steps(rng, 16))
    feed(sig_worst(rng, 6))
    feed(sig_quiet(rng, 12))                    # coded again after fallbacks
    feed(sig_quiet(rng, 8, amp=300, own=200), restart=True)
    for want in (MAX_CODED, MAX_CODED + 1, MAX_CODED, MAX_CODED + 1):
        feed([sample_of_length(rng, enc.state, done[-1][0], want)])
    feed(sig_quiet(rng, 6, amp=300, own=200))

    # The top of the state range. Each run starts with a keyframe of its own,
    # so no keyframe falls inside it.
    for maker in (sig_worst, sig_alternate):
        feed(sig_quiet(rng, 1), restart=True)
        feed(maker(rng, 30))
        held = done[-1][0]
        feed([list(held)])                      # u = 0: the code is all k
        for _ in range(8):
            feed([[clamp16(x + rng.noise(20)) for x in held]])
    missing = [name for name, seen in _reached(done).items() if not seen]
    if missing:
        raise RuntimeError("the vectors never reach: %s" % ", ".join(missing))

    samples, meta, payload = [], [], []
    for row, restart, rec in done:
        samples.extend("%04x" % (x & 0xFFFF) for x in row)
        meta.append("%08x" % (int(restart) << 28 | rec.flags << 24
                              | rec.type << 20 | len(rec.payload)))
        payload.extend("%02x" % b for b in rec.payload)
    state = []
    for x1, a, c0, c1, c2, c3 in enc.state.dump():
        word = ((x1 & 0xFFFF) | a << 16 | c0 << 36 | c1 << 57 | c2 << 78
                | c3 << 99)
        state.append("%030x" % word)
    counts = [len(done), VEC_KEY_INTERVAL, len(payload)]

    def text(lines):
        return "".join(line + "\n" for line in lines)

    files = {
        "codec_samples.mem": text(samples),
        "codec_meta.mem": text(meta),
        "codec_payload.mem": text(payload),
        "codec_state.mem": text(state),
        "codec_counts.mem": text("%08x" % v for v in counts),
    }
    files["README.md"] = VEC_README % {
        "n": len(done), "key": VEC_KEY_INTERVAL, "bytes": len(payload),
        "words": len(samples)}
    return files, done


VEC_README = """\
# Codec test vectors

Made-up data only. Written by `python3 tools/rev1/codec_ref.py vectors`; do not
edit. `... vectors --check` fails if a file differs. The codec is defined in
`docs/rev1/CODEC.md`. All files are hex text for `$readmemh`, one word a line.

One stream of %(n)d samples of 128 channels, `key_interval` %(key)d. Before the first
sample the codec is as after reset.

| File | Word | Words | Content |
|---|---|---|---|
| `codec_counts.mem` | 32 bit | 3 | number of samples (%(n)d), `key_interval` (%(key)d), number of payload bytes (%(bytes)d) |
| `codec_samples.mem` | 16 bit | %(words)d | the input: word `128*s + c` is channel `c` of sample `s` |
| `codec_meta.mem` | 32 bit | %(n)d | what sample `s` must be sent as, see below |
| `codec_payload.mem` | 8 bit | %(bytes)d | all expected payloads, one after the other, in payload byte order |
| `codec_state.mem` | 120 bit | 128 | state of channels 0 to 127 after the last sample |

A word of `codec_meta.mem`:

| Bits | Meaning |
|---|---|
| 11:0 | `payload_len`. The payload of sample `s` starts after those of samples 0 to `s-1` |
| 23:20 | record `type`: 0 RAW16, 2 COMPRESSED |
| 27:24 | record flags: 2 codec enabled, 4 KEYFRAME |
| 28 | restart: set `count` to 0 (clear the counters) before this sample |

So `02200070` is a coded sample of 112 bytes, `06000100` a keyframe, `02000100`
a fallback and `12...` or `16...` follows a restart.

The stream reaches the top of the state range (`A` at 2^19 and above, a cost at
2^20 and above, `k` = 15 in a coded payload); the writer fails if it does not.

These files replace the ones sketched in sections 7.2 and 7.3 of
`docs/rev1/briefs/C1.md`.

`codec_state.mem` is laid out as the state memory of `CODEC.md` section 9:
`x1` [15:0], `A` [35:16], `cost[0]` [56:36], `cost[1]` [77:57], `cost[2]`
[98:78], `cost[3]` [119:99].
"""


def cmd_vectors(check):
    files, done = build_vectors()
    if not check:
        os.makedirs(VEC_DIR, exist_ok=True)
        for name, text in files.items():
            with open(os.path.join(VEC_DIR, name), "w", newline="\n") as f:
                f.write(text)
        print("wrote %d files, %d bytes, %d samples"
              % (len(files), sum(map(len, files.values())), len(done)))
        return 0
    bad = 0
    for name, text in files.items():
        try:
            with open(os.path.join(VEC_DIR, name), "rb") as f:
                same = f.read() == text.encode("ascii")
        except OSError:
            same = False
        if not same:
            print("DIFFERS: %s" % name)
            bad += 1
    print("vectors --check: %s" % ("FAILED" if bad else "PASSED"))
    return 1 if bad else 0


# -------------------------------------------------------------------- selftest

class _Tally:
    def __init__(self):
        self.run = 0
        self.failed = 0

    def __call__(self, name, fn):
        """A check passes only if fn() returns True without raising."""
        self.run += 1
        try:
            result = fn()
        except Exception as exc:                # a broken codec must not hide
            result = "%s: %s" % (type(exc).__name__, exc)
        if result is not True:
            self.failed += 1
        print("  %s  %s%s" % ("pass" if result is True else "FAIL", name,
                              "" if result in (True, False) else
                              "  (%s)" % result))


def _expect(got, want):
    return True if got == want else "got %r, want %r" % (got, want)


def _step(keyframe, sample):
    """Keyframe, then one coded sample. Returns (state, coded bytes)."""
    state = State()
    state.keyframe(keyframe)
    return state, encode_sample(state, sample)[0]


def _spec_coder_table():
    rows = ((1024, 100, "01100100", 1060),
            (1024, 0, "1000000", 960),
            (1024, 767, "000000000001111111", 1727),
            (1024, 768, "000000000000" "0000001100000000", 1728),
            (0, 3, "0001", 3))
    for a, u, bits, new_a in rows:
        value, length = code_for(a, u)
        got = format(value, "0%db" % length)
        ch = Channel(0)
        ch.a = a
        _update(ch, 0, [0] * 4, u)
        if (got, ch.a) != (bits, new_a):
            return "A=%d u=%d: %s, new A %d" % (a, u, got, ch.a)
    return True


def _spec_example():
    """Section 8, four channels."""
    state = State()
    dec = State()
    key = [100, 200, -50, 0]
    state.keyframe(key)
    dec.keyframe(key)
    steps = (
        ([110, 209, 950, 3], "a9100001f100001754",
         [(110, 980, 72, 72, 10, 72), (209, 964, 71, 66, 2, 63),
          (950, 2948, 1062, 1058, 994, 1053), (3, 2453, 65, 559, 747, 1059)]),
        ([125, 221, 960, 0], "fa282850",
         [(125, 949, 85, 85, 25, 85), (221, 906, 81, 69, 3, 65),
          (960, 2766, 1039, 1029, 964, 1023), (0, 2305, 66, 550, 734, 1039)]))
    for sample, hexbytes, after in steps:
        coded = encode_sample(state, sample)[0]
        if coded.hex() != hexbytes:
            return "payload %s, want %s" % (coded.hex(), hexbytes)
        if state.dump() != after:
            return "state %r" % (state.dump(),)
        if decode_sample(dec, coded) != sample or dec.dump() != after:
            return "decoder disagrees"
    return True


def _spec_zero():
    enc, dec = StreamEncoder(1000), StreamDecoder()
    sizes = []
    for _ in range(61):
        rec = enc.encode([0] * NCH)
        if dec.push(rec) != [0] * NCH:
            return "decoder disagrees"
        sizes.append(rec)
    if sizes[1].payload != bytes.fromhex("81020408102040") * 16:
        return "first sample after the keyframe is wrong"
    first16 = next(i for i, r in enumerate(sizes) if len(r.payload) == 16)
    return _expect((first16, sizes[59].payload), (59, b"\xff" * 16))


def _corner_wide_step():
    # left = 65535: predictions clamp, e wraps, the costs use the true error
    state, coded = _step([-32768, 32000], [32767, 32767])
    return _expect((coded.hex(), state.dump()), (
        "8300", [(32767, 961, 65597, 65597, 65535, 65597),
                 (32767, 960, 829, 62, 0, 62)]))


def _corner_negative_shift():
    # left = -1: -1 >> 1 and -3 >> 2 are both -1
    state, coded = _step([100, 100], [99, 100])
    return _expect((coded.hex(), state.dump()[1]),
                   ("8308", (100, 962, 62, 63, 1, 63)))


def _corner_tie():
    ch = Channel(0)
    for cost, best in (([5, 5, 5, 5], 0), ([9, 5, 5, 5], 1),
                       ([9, 9, 5, 5], 2), ([9, 9, 9, 5], 3)):
        ch.cost = cost
        got = _predict(ch, 8)[1]
        if got != (0, 4, 6, 8)[best]:
            return "costs %r: prediction %d" % (cost, got)
    return True


def _limits():
    """The largest state values do not grow (section 3)."""
    ch = Channel(-32768)
    ch.a = 2 ** 20 - 1
    ch.cost = [2 ** 21 - 1] * 4
    _update(ch, 32767, [-32768] * 4, 65535)
    return _expect((ch.a, ch.cost), (2 ** 20 - 1, [2 ** 21 - 1] * 4))


def _stream(rows, key_interval):
    enc = StreamEncoder(key_interval)
    return [enc.encode(r) for r in rows]


def _roundtrip(rows, key_interval, need=()):
    """Every sample back exactly; records obey sections 4 and 5."""
    recs = _stream(rows, key_interval)
    dec = StreamDecoder()
    seen = set()
    for t, (row, rec) in enumerate(zip(rows, recs)):
        key = t % max(key_interval, 1) == 0
        if key != bool(rec.flags & F_KEYFRAME):
            return "sample %d: keyframe flag wrong" % t
        if rec.type == COMPRESSED:
            seen.add("coded")
            if not (16 <= len(rec.payload) <= 252
                    and rec.flags == F_CODEC):
                return "sample %d: bad coded record" % t
        else:
            seen.add("keyframe" if key else "fallback")
            if rec.payload != raw_payload(row):
                return "sample %d: bad raw payload" % t
        if dec.push(rec) != row:
            return "sample %d: decoded values differ" % t
    missing = set(need) - seen
    return True if not missing else "data never gave a %s" % missing


def _loss(rows, key_interval, lost, seq0=0, offset0=0, costs=True):
    """Drop records; check exactly which samples still come out."""
    enc = StreamEncoder(key_interval)
    enc.seq = seq0
    enc.offset = offset0
    recs = [enc.encode(r) for r in rows]
    dec = StreamDecoder()
    valid = False
    previous = None
    silent = 0
    for t, (row, rec) in enumerate(zip(rows, recs)):
        if t in lost:
            continue
        if previous != t - 1:
            valid = False
        previous = t
        if rec.flags & F_KEYFRAME:
            valid = True
        got = dec.push(rec)
        want = row if rec.type == RAW16 or valid else None
        if got != want:
            return "sample %d: %s" % (
                t, "gave values it should not have"
                if want is None else "lost or wrong")
        silent += got is None
    if costs and not silent:
        return "the loss cost nothing: the case does not test recovery"
    return True


def _toggle():
    """Codec off and on again, then the counters cleared."""
    rng = Rand(7)
    rows = sig_quiet(rng, 40)
    enc, dec = StreamEncoder(16), StreamDecoder()
    for t, row in enumerate(rows):
        if t == 10:
            enc.set_codec(False)
        if t == 15:
            enc.set_codec(True)
        if t == 23:
            enc.clear()
        rec = enc.encode(row)
        flags = (0 if 10 <= t < 15 else
                 F_CODEC | F_KEYFRAME if t in (0, 15, 23, 39) else F_CODEC)
        if rec.flags != flags or (t == 23 and rec.seq != 0):
            return "sample %d: flags %d seq %d" % (t, rec.flags, rec.seq)
        if dec.push(rec) != row:
            return "sample %d: decoded values differ" % t
    return True


def _damage():
    for seed in range(11, 40):                  # one whose last byte is padded
        rows = sig_quiet(Rand(seed), 3)
        state = State()
        state.keyframe(rows[0])
        if encode_sample(state, rows[1])[1] % 8:
            break
    else:
        return "no case with a padded payload"
    recs = _stream(rows, 100)
    p = recs[1].payload
    bad = [("short", p[:-1]), ("empty", b""), ("zero byte added", p + b"\0"),
           ("padding bit set", p[:-1] + bytes([p[-1] | 1]))]
    for name, payload in bad:
        dec = StreamDecoder()
        dec.push(recs[0])
        if dec.push(recs[1]._replace(payload=payload)) is not None:
            return "%s: accepted" % name
        if dec.valid or dec.push(recs[2]) is not None:
            return "%s: decoder stayed valid" % name
    # u over 16 bits: k = 15, two zeros, then the 1
    state = State()
    state.keyframe([0])
    state.ch[0].a = 2 ** 20 - 1
    try:
        decode_sample(state, b"\x20\x00\x00")
    except Damaged as exc:
        return True if "16 bits" in str(exc) else str(exc)
    return "u over 16 bits accepted"


def _reorder():
    rng = Rand(13)
    rows = sig_quiet(rng, 30)
    enc = StreamEncoder(8)
    enc.seq = MASK32 - 11                       # wraps inside the run
    enc.offset = MASK32 - 1999                  # and so does the offset
    recs = [enc.encode(r) for r in rows]
    mixed = list(recs)
    for i in range(len(mixed) - 1, 0, -1):
        j = rng.word() % (i + 1)
        mixed[i], mixed[j] = mixed[j], mixed[i]
    dec = StreamDecoder()
    got = [dec.push(r) for r in in_order(mixed + mixed[:5])]
    return True if got == rows else "reordered records decode wrongly"


def _restart_lost_keyframe():
    """Counters cleared and the new keyframe lost: seq 0 then seq 1."""
    rows = sig_quiet(Rand(19), 3, amp=300, own=200)
    enc, dec = StreamEncoder(64), StreamDecoder()
    old = enc.encode(rows[0])
    enc.clear()
    enc.encode(rows[1])                         # lost
    new = enc.encode(rows[2])
    if (old.seq, new.seq, new.type) != (0, 1, COMPRESSED):
        return "the case is not set up"
    dec.push(old)
    return _expect(dec.push(new), None)


def _restart_mixed():
    """Old and restarted records together, the first two new ones lost."""
    rng = Rand(23)
    rows = sig_quiet(rng, 20, amp=300, own=200)
    enc = StreamEncoder(64)
    old = [enc.encode(r) for r in rows[:6]]
    enc.clear()
    new = [enc.encode(r) for r in rows[6:]]
    dec = StreamDecoder()
    got = [dec.push(r) for r in in_order(new[2:] + old)]
    return _expect(got, rows[:6] + [None] * 12)


def _other_records():
    """Sensor, time and status records between EMG records cost nothing."""
    rows = sig_quiet(Rand(29), 20)
    enc, dec = StreamEncoder(64), StreamDecoder()
    for t, row in enumerate(rows):
        if t % 3 == 1:
            for size in (14, 7, 12, 28):        # all four at once: 176 bytes
                enc.other_record(size)
        rec = enc.encode(row)
        other = Record(t, 3, 0, bytes(14), 0, 0)
        if dec.push(other) is not None or dec.push(rec) != row:
            return "sample %d: decoded values differ" % t
    return True


def _bad_fields():
    """Records the coder cannot have made give nothing and end `valid`."""
    rows = sig_quiet(Rand(31), 3)
    recs = _stream(rows, 100)
    key, coded = recs[0], recs[1]
    bad = [("raw, 255 bytes", key._replace(payload=key.payload[:-1])),
           ("raw, 257 bytes", key._replace(payload=key.payload + b"\0")),
           ("raw, 64 channels", key._replace(n_ch=64)),
           ("coded, 64 channels", coded._replace(n_ch=64)),
           ("coded, 15 bytes", coded._replace(payload=b"\xff" * 15)),
           ("coded, 253 bytes", coded._replace(payload=bytes(253))),
           ("coded, codec bit clear", coded._replace(flags=0)),
           ("coded, keyframe bit set",
            coded._replace(flags=F_CODEC | F_KEYFRAME))]
    for name, rec in bad:
        dec = StreamDecoder()
        if rec.type == COMPRESSED:
            dec.push(key)
        if dec.push(rec) is not None or dec.valid:
            return "%s: accepted" % name
    dec = StreamDecoder()                       # KEYFRAME without codec bit
    got = dec.push(key._replace(flags=F_KEYFRAME))
    return _expect((got, dec.valid), (rows[0], False))


def _damaged_everywhere():
    """Every bit flipped and every cut: values or None, never an exception."""
    rows = sig_quiet(Rand(37), 3)
    recs = _stream(rows, 100)
    p = recs[1].payload
    cases = [p[:n] for n in range(len(p))]
    for i in range(8 * len(p)):
        b = bytearray(p)
        b[i >> 3] ^= 0x80 >> (i & 7)
        cases.append(bytes(b))
    for payload in cases:
        dec = StreamDecoder()
        dec.push(recs[0])
        got = dec.push(recs[1]._replace(payload=payload))
        if got is None and dec.valid:
            return "rejected but still valid"
        if got is not None and len(got) != NCH:
            return "%d values" % len(got)
    return True


def _every_k():
    """k = 0 to 15; q = 11, 12 and 13; u = 65535."""
    for k in range(16):
        a = 32 << (k - 1) if k else 0
        if rice_k(a) != k:
            return "rice_k(%d) is not %d" % (a, k)
        for u in (0, (11 << k), (12 << k), (13 << k), 65535):
            if u > 65535:
                continue
            value, length = code_for(a, u)
            q = u >> k
            want = 28 if q >= 12 else q + 1 + k
            if length != want or value >> length:
                return "k=%d u=%d: length %d" % (k, u, length)
            enc, dec = State(), State()
            for st in (enc, dec):
                st.keyframe([0])
                st.ch[0].a = a
            x = unfold(u)
            coded = encode_sample(enc, [x])[0]
            if len(coded) != (want + 7) // 8:
                return "k=%d u=%d: %d bytes" % (k, u, len(coded))
            if decode_sample(dec, coded) != [x] or dec.dump() != enc.dump():
                return "k=%d u=%d: decoder disagrees" % (k, u)
    return True


def _every_loss_position():
    rows = sig_quiet(Rand(41), 40, amp=300, own=200)
    for lost in range(33):                      # keyframes at 0, 16 and 32
        got = _loss(rows, 16, {lost}, costs=lost % 16 != 15)
        if got is not True:
            return "record %d lost: %s" % (lost, got)
    return True


def _raw_literal():
    return _expect(raw_payload([1, -2, 32767, -32768]).hex(),
                   "0100feffff7f0080")


def _key_interval_width():
    for bad in (-1, 65536):
        try:
            StreamEncoder(bad)
        except ValueError:
            continue
        return "key_interval %d accepted" % bad
    StreamEncoder(65535)
    return True


def _boundary():
    rng = Rand(17)
    enc, dec = StreamEncoder(1000), StreamDecoder()
    rows = sig_quiet(rng, 8, amp=300, own=200)
    for row in rows:
        dec.push(enc.encode(row))
    last = rows[-1]
    for want in (MAX_CODED, MAX_CODED + 1, MAX_CODED, MAX_CODED + 1):
        last = sample_of_length(rng, enc.state, last, want)
        rec = enc.encode(last)
        kind = (COMPRESSED, 252) if want <= 252 else (RAW16, 256)
        if (rec.type, len(rec.payload)) != kind:
            return "%d coded bytes sent as type %d" % (want, rec.type)
        if dec.push(rec) != last or dec.state.dump() != enc.state.dump():
            return "decoder disagrees at %d bytes" % want
    after = sig_quiet(rng, 1)[0]
    return True if dec.push(enc.encode(after)) == after else "state after"


def selftest():
    t = _Tally()

    def data(seed, maker, n):
        return maker(Rand(seed), n)

    t("section 3, coder examples", _spec_coder_table)
    t("section 8, worked example", _spec_example)
    t("section 8, 128 channels of zero", _spec_zero)
    t("corner: full-scale step, clamp and wrap", _corner_wide_step)
    t("corner: negative left", _corner_negative_shift)
    t("corner: tie takes the lowest j", _corner_tie)
    t("corner: state limits", _limits)
    t("every k, q of 11 to 13, u of 65535", _every_k)
    t("RAW16 byte order", _raw_literal)
    t("key_interval is 16 bits", _key_interval_width)

    t("round trip: quiet noise", lambda: _roundtrip(
        data(1, sig_quiet, 200), 64, ("coded", "keyframe")))
    t("round trip: bursts", lambda: _roundtrip(
        data(2, sig_bursts, 120), 50, ("coded",)))
    t("round trip: full-scale steps", lambda: _roundtrip(
        data(3, sig_steps, 96), 40, ("coded", "fallback")))
    t("round trip: constant channels", lambda: _roundtrip(
        data(4, sig_constant, 80), KEY_INTERVAL_RESET, ("coded",)))
    t("round trip: worst case, raw fallback", lambda: _roundtrip(
        data(5, sig_worst, 40), 16, ("fallback",)))
    t("round trip: worst case then quiet", lambda: _roundtrip(
        data(6, sig_quiet, 20) + data(7, sig_worst, 4)
        + data(8, sig_quiet, 20), 1000, ("coded", "fallback")))
    for key in (0, 1, 2):
        t("round trip: key_interval %d" % key, lambda: _roundtrip(
            data(9, sig_quiet, 7), key, ("keyframe",)))
    t("payloads of 252 and 253 bytes", _boundary)

    quiet = data(10, sig_quiet, 100)
    loud = data(12, sig_quiet, 20) + data(13, sig_worst, 8) + data(14, sig_quiet, 40)
    t("loss: one record", lambda: _loss(quiet, 16, {5}))
    t("loss: several, a keyframe among them", lambda: _loss(
        quiet, 16, {1, 30, 31, 32, 33, 70}))
    t("loss: the first keyframe", lambda: _loss(quiet, 16, {0}))
    t("loss: then raw fallbacks, then coded", lambda: _loss(loud, 32, {10}))
    t("loss: across the wrap of seq", lambda: _loss(
        quiet, 16, {20, 21}, seq0=MASK32 - 20))
    t("loss: at each position between keyframes", _every_loss_position)
    t("loss: across the wrap of the offset", lambda: _loss(
        quiet, 16, {20, 21}, offset0=MASK32 - 3999))
    t("reordered and repeated records", _reorder)
    t("restart: new keyframe lost", _restart_lost_keyframe)
    t("restart: old and new records mixed", _restart_mixed)
    t("other record types between EMG records", _other_records)
    t("impossible lengths, flags, channel count", _bad_fields)
    t("every bit flipped, every cut", _damaged_everywhere)
    t("codec off and on, counters cleared", _toggle)
    t("damaged payloads", _damage)

    if t.failed:
        print("SELFTEST FAILED: %d of %d checks" % (t.failed, t.run))
        return 1
    print("SELFTEST PASSED: %d checks" % t.run)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="codec_ref.py",
                                 description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="command", required=True)
    sub.add_parser("selftest", help="check the codec on made-up data")
    vec = sub.add_parser("vectors", help="write the test vectors")
    vec.add_argument("--check", action="store_true",
                     help="compare with the files instead of writing them")
    args = ap.parse_args(argv)
    if args.command == "selftest":
        return selftest()
    return cmd_vectors(args.check)


if __name__ == "__main__":
    sys.exit(main())
