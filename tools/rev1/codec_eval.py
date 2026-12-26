#!/usr/bin/env python3
"""Measure the six codec candidates of docs/rev1/briefs/C1.md.

This is a measurement tool. It needs numpy and is not run by CI. It reads
recordings from a directory outside the repository and writes only ratios and
counts.

There are three separate pieces of codec code, on purpose:

- the fast path (`fast`): numpy over the channels, one loop over samples. It
  only counts bytes. All tables come from it.
- `PlainEncoder`: channel by channel, produces real bytes.
- `PlainDecoder`: reads those bytes. It is given payload, type and flags only.

Before any table is written, every candidate is encoded and decoded on a slice
of every view and on synthetic cases. The decoded samples must equal the input
and the plain encoder's per-sample lengths must equal the fast path's.

Usage:
    codec_eval.py --data DIR --out DIR [--jobs N] [--check-samples N]
"""

import argparse
import json
import multiprocessing
import os
import sys
import time

import numpy as np

NCH = 128
CANDIDATES = ("K1", "K2", "K3", "K4", "K5", "K6")
DATASETS = ("capgmyo_dba_s1", "cemhsey_s1_d1t1", "hyser_1dof_f1_s1",
            "otb_hdsemg_vl")
SHORT = {"capgmyo_dba_s1": "capgmyo", "cemhsey_s1_d1t1": "cemhsey",
         "hyser_1dof_f1_s1": "hyser", "otb_hdsemg_vl": "otb"}
KEY_INTERVALS = (256, 1024, 4096)
QMAX = 12
AVG_SHIFT = 4
MAX_CODED = 252
RAW_BYTES = 256
T_RAW16 = 0
T_COMPRESSED = 2
F_CODEC = 2
F_KEYFRAME = 4
STUDY_SAMPLES = 15000

# name -> (initial weights, right shift of the weighted sum, weight limit)
WEIGHTS = {"K4": ((-32, -16, 192), 8, 512),
           "K5": ((-32, -16, 128, 64), 8, 512),
           "K6": ((-128, -64, 512, 256), 10, 2048)}
COST_INIT = (64, 64, 0, 64)


# ---------------------------------------------------------------- fast path --

def _bitlen(v):
    """Bit length of each element of a non-negative integer array."""
    return np.frexp(v)[1].astype(np.int64)


def _shift_right_neighbour(d, n):
    """d[c-n], zero where the neighbour does not exist."""
    out = np.zeros_like(d)
    out[n:] = d[:-n]
    return out


def fast(x, cand, keys, qmax=QMAX, shift=AVG_SHIFT):
    """Code bits of every sample of x [samples, channels].

    keys is a bool array, True where the sample is a keyframe. Returns
    (bits per sample, -1 for a keyframe; number of escape codes).
    """
    x = x.astype(np.int64)
    ns, nc = x.shape
    bits = np.full(ns, -1, dtype=np.int64)
    escapes = 0
    weighted = cand in WEIGHTS
    if weighted:
        init, psh, lim = WEIGHTS[cand]
        nw = len(init)
        w0 = np.array(init, dtype=np.int64)[:, None].repeat(nc, axis=1)
    cost0 = np.array(COST_INIT, dtype=np.int64)[:, None].repeat(nc, axis=1)
    chan = np.arange(nc)
    x1 = h1 = h2 = a = cost = w = None
    for t in range(ns):
        cur = x[t]
        if keys[t]:
            x1 = cur
            h1 = np.zeros(nc, dtype=np.int64)
            h2 = np.zeros(nc, dtype=np.int64)
            a = np.full(nc, 64 << shift, dtype=np.int64)
            cost = cost0.copy()
            if weighted:
                w = w0.copy()
            continue
        d = cur - x1
        if cand == "K1":
            p = x1
        elif cand == "K2":
            g = _shift_right_neighbour(d, 1)
            p = np.clip(x1 + ((7 * g) >> 3), -32768, 32767)
        elif cand == "K3":
            g = _shift_right_neighbour(d, 1)
            pj = np.clip(x1 + np.stack((np.zeros_like(g), g >> 1,
                                        (3 * g) >> 2, g)), -32768, 32767)
            p = pj[np.argmin(cost, axis=0), chan]   # argmin: lowest j on a tie
            cost = cost + np.abs(cur - pj) - (cost >> 5)
        else:
            f = [h1, h2, _shift_right_neighbour(d, 1)]
            if nw == 4:
                f.append(_shift_right_neighbour(d, 16))
            f = np.stack(f)
            p = np.clip(x1 + ((w * f).sum(axis=0) >> psh), -32768, 32767)
        e = ((cur - p + 32768) & 0xFFFF) - 32768
        u = np.where(e >= 0, 2 * e, -2 * e - 1)
        k = _bitlen(a >> (shift + 1))
        q = u >> k
        esc = q >= qmax
        bits[t] = np.where(esc, qmax + 16, q + 1 + k).sum()
        escapes += int(np.count_nonzero(esc))
        if weighted:
            if cand == "K6":
                s = np.maximum(_bitlen(a >> shift) - 2, 0)
                ze = np.sign(e) * np.minimum(np.abs(e) >> s, 7)
                zf = np.sign(f) * np.minimum(np.abs(f) >> s, 7)
                w = np.clip(w + ze * zf, -lim, lim - 1)
            else:
                w = np.clip(w + np.sign(e) * np.sign(f), -lim, lim - 1)
            h2 = h1
            h1 = d
        a = a + u - (a >> shift)
        x1 = cur
    return bits, escapes


def keyframe_mask(ns, interval, restart=-1):
    """interval 0 here means: only the first sample (the study run)."""
    keys = np.zeros(ns, dtype=bool)
    count = 0
    for t in range(ns):
        if t == restart:
            count = 0
        keys[t] = count == 0 if interval == 0 else count % interval == 0
        count += 1
    return keys


# ------------------------------------------------- plain encoder and decoder --

def _sgn(v):
    return (v > 0) - (v < 0)


def _limit(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class PlainEncoder:
    """Channel by channel, real bytes. Shares only constants."""

    def __init__(self, cand, qmax=QMAX, shift=AVG_SHIFT):
        self.cand, self.qmax, self.shift = cand, qmax, shift
        self.ch = None

    def _keyframe(self, sample):
        init = WEIGHTS[self.cand][0] if self.cand in WEIGHTS else ()
        self.ch = [{"x1": v, "h1": 0, "h2": 0, "A": 64 << self.shift,
                    "cost": list(COST_INIT), "w": list(init)} for v in sample]

    def encode(self, sample, keyframe):
        """Returns (type, flags, payload, coded bit count or None)."""
        raw = b"".join((v & 0xFFFF).to_bytes(2, "little") for v in sample)
        if keyframe:
            self._keyframe(sample)
            return T_RAW16, F_CODEC | F_KEYFRAME, raw, None
        out = []
        d = []
        for c, x in enumerate(sample):
            s = self.ch[c]
            x1 = s["x1"]
            d.append(x - x1)
            left = d[c - 1] if c >= 1 else 0
            up = d[c - 16] if c >= 16 else 0
            pj, f = None, None
            if self.cand == "K1":
                pred = x1
            elif self.cand == "K2":
                pred = x1 + ((7 * left) >> 3)
            elif self.cand == "K3":
                pj = [_limit(x1 + g, -32768, 32767) for g in
                      (0, left >> 1, (3 * left) >> 2, left)]
                pred = pj[s["cost"].index(min(s["cost"]))]
            else:
                f = [s["h1"], s["h2"], left, up][:len(s["w"])]
                total = sum(w * v for w, v in zip(s["w"], f))
                pred = x1 + (total >> WEIGHTS[self.cand][1])
            pred = _limit(pred, -32768, 32767)
            e = (x - pred) & 0xFFFF
            if e >= 32768:
                e -= 65536
            u = 2 * e if e >= 0 else -2 * e - 1

            k = (s["A"] >> (self.shift + 1)).bit_length()
            q = u >> k
            if q < self.qmax:
                out.append("0" * q + "1")
                if k:
                    out.append(format(u & ((1 << k) - 1), "0%db" % k))
            else:
                out.append("0" * self.qmax + format(u, "016b"))

            if pj is not None:
                s["cost"] = [co + abs(x - p) - (co >> 5)
                             for co, p in zip(s["cost"], pj)]
            if f is not None:
                lim = WEIGHTS[self.cand][2]
                if self.cand == "K6":
                    sc = max((s["A"] >> self.shift).bit_length() - 2, 0)

                    def z(v):
                        return _sgn(v) * min(abs(v) >> sc, 7)
                else:
                    z = _sgn
                s["w"] = [_limit(w + z(e) * z(v), -lim, lim - 1)
                          for w, v in zip(s["w"], f)]
                s["h2"] = s["h1"]
                s["h1"] = d[c]
            s["A"] += u - (s["A"] >> self.shift)
            s["x1"] = x
        text = "".join(out)
        nbits = len(text)
        nbytes = (nbits + 7) // 8
        if nbytes > MAX_CODED:
            return T_RAW16, F_CODEC, raw, nbits
        payload = int(text + "0" * (nbytes * 8 - nbits), 2).to_bytes(nbytes, "big")
        return T_COMPRESSED, F_CODEC, payload, nbits


class Damaged(Exception):
    pass


class PlainDecoder:
    """Rebuilds samples from (type, flags, payload) only."""

    def __init__(self, cand, qmax=QMAX, shift=AVG_SHIFT):
        self.cand, self.qmax, self.shift = cand, qmax, shift
        init = WEIGHTS[cand][0] if cand in WEIGHTS else ()
        self.init = list(init)
        self.valid = False

    def push(self, rtype, flags, payload):
        raw = None
        if rtype == T_RAW16:
            raw = [int.from_bytes(payload[2 * c:2 * c + 2], "little",
                                  signed=True) for c in range(NCH)]
            if flags & F_KEYFRAME:
                self.prev = list(raw)
                self.d1 = [0] * NCH
                self.d2 = [0] * NCH
                self.acc = [64 << self.shift] * NCH
                self.costs = [list(COST_INIT) for _ in range(NCH)]
                self.wts = [list(self.init) for _ in range(NCH)]
                self.valid = True
                return raw
        if not self.valid:
            raise Damaged("no keyframe yet")

        pos = 0
        stream = "" if raw is not None else "".join(
            format(b, "08b") for b in payload)
        values = []
        diffs = []
        for c in range(NCH):
            last = self.prev[c]
            left = diffs[c - 1] if c > 0 else 0
            preds = None
            feats = None
            if self.cand == "K1":
                guess = last
            elif self.cand == "K2":
                guess = last + ((left << 3) - left >> 3)
            elif self.cand == "K3":
                preds = []
                for gain in (0, left >> 1, 3 * left >> 2, left):
                    preds.append(min(32767, max(-32768, last + gain)))
                best = 0
                for j in range(1, 4):
                    if self.costs[c][j] < self.costs[c][best]:
                        best = j
                guess = preds[best]
            else:
                feats = [self.d1[c], self.d2[c], left]
                if len(self.init) == 4:
                    feats.append(diffs[c - 16] if c > 15 else 0)
                acc = 0
                for i, v in enumerate(feats):
                    acc += self.wts[c][i] * v
                guess = last + (acc >> WEIGHTS[self.cand][1])
            guess = min(32767, max(-32768, guess))

            mean = self.acc[c] >> self.shift
            if raw is None:
                k = (mean >> 1).bit_length()
                one = stream.find("1", pos, pos + self.qmax)
                if one < 0:
                    pos += self.qmax
                    if pos + 16 > len(stream):
                        raise Damaged("ran out in an escape")
                    u = int(stream[pos:pos + 16], 2)
                    pos += 16
                else:
                    q = one - pos
                    pos = one + 1
                    if pos + k > len(stream):
                        raise Damaged("ran out in the low bits")
                    u = q << k
                    if k:
                        u |= int(stream[pos:pos + k], 2)
                    pos += k
                e = -((u + 1) >> 1) if u & 1 else u >> 1
                value = ((guess + e + 0x8000) & 0xFFFF) - 0x8000
            else:
                value = raw[c]
                e = ((value - guess + 0x8000) & 0xFFFF) - 0x8000
                u = (e << 1) ^ (e >> 16)

            diff = value - last
            if preds is not None:
                for j in range(4):
                    old = self.costs[c][j]
                    self.costs[c][j] = old - (old >> 5) + abs(value - preds[j])
            if feats is not None:
                if self.cand == "K6":
                    drop = max(mean.bit_length() - 2, 0)
                    steps = []
                    for v in [e] + feats:
                        m = min(7, abs(v) >> drop)
                        steps.append(-m if v < 0 else m)
                else:
                    steps = [(v > 0) - (v < 0) for v in [e] + feats]
                top = WEIGHTS[self.cand][2]
                for i in range(len(feats)):
                    moved = self.wts[c][i] + steps[0] * steps[i + 1]
                    self.wts[c][i] = min(top - 1, max(-top, moved))
                self.d2[c] = self.d1[c]
                self.d1[c] = diff
            self.acc[c] += u - mean
            self.prev[c] = value
            values.append(value)
            diffs.append(diff)
        if raw is None:
            tail = stream[pos:]
            if len(tail) >= 8 or "1" in tail:
                raise Damaged("bad padding")
        return values


# ---------------------------------------------------------- synthetic cases --

def lfsr_table(ns):
    """CONTRACTS.md section 3: seed ch+1, emit then advance."""
    s = np.arange(1, NCH + 1, dtype=np.int64)
    out = np.empty((ns, NCH), dtype=np.int64)
    for t in range(ns):
        out[t] = s
        s = (s >> 1) ^ np.where(s & 1, 0xB400, 0)
    return out


def synthetic_cases(cand, qmax=QMAX, shift=AVG_SHIFT):
    """The cases of brief 7.3 as (name, x, interval, restart)."""
    def signed(v):
        return ((v + 32768) & 0xFFFF) - 32768

    def realistic(ns):
        t = np.arange(ns)[:, None]
        phase = (t + 8 * np.arange(NCH)) % 256
        tri = np.where(phase < 128, phase * 128 - 8192,
                       (255 - phase) * 128 - 8192)
        return tri + (lfsr_table(ns) >> 12) - 8

    def slow_triangle(ns):
        phase = np.arange(ns) % 64
        return (np.where(phase < 32, phase, 63 - phase) * 256 - 4096)[:, None]

    def common(ns):
        return slow_triangle(ns) + (lfsr_table(ns) >> 12) - 8

    out = [("realistic", realistic(40), 16, -1),
           ("check", signed(lfsr_table(20)), 16, -1),
           ("zero", np.zeros((40, NCH), dtype=np.int64), 16, -1)]

    t = np.arange(40)[:, None]
    c = np.arange(NCH)[None, :]
    phase = np.where(t < 14, t, np.where(t < 27, c + 0 * t, t + c))
    out.append(("extremes", np.where(phase % 2 == 0, -32768, 32767), 16, -1))

    out.append(("common", common(48), 16, -1))
    sign = np.where(np.arange(NCH) % 2 == 0, 1, -1)
    out.append(("opposed", common(48) * sign, 16, -1))

    spikes = (lfsr_table(48) >> 12) - 8
    for i, at in enumerate((5, 11, 21, 29, 37, 43)):
        spikes[at:, (37 * i + 3) % NCH] += 20000 if i % 2 == 0 else -20000
    out.append(("spikes", spikes, 16, -1))

    # The noise amplitude is searched until both edge lengths occur.
    noise = (lfsr_table(48) >> 4) - 2048
    keys = keyframe_mask(48, 16)
    for amp in range(200, 40000):
        x = signed((noise * amp) >> 11)
        bits = fast(x[:16], cand, keys[:16], qmax, shift)[0]
        mean_len = bits[1:].mean() / 8
        if mean_len < 246:
            continue
        if mean_len > 260:
            break
        lengths = set(((fast(x, cand, keys, qmax, shift)[0] + 7) // 8).tolist())
        if MAX_CODED in lengths and MAX_CODED + 1 in lengths:
            out.append(("limit", x, 16, -1))
            break
    if out[-1][0] != "limit":
        raise SystemExit("limit case: no amplitude gives 252 and 253 for "
                         + cand)

    out.append(("restart", common(40), 5, 23))
    return out


# ------------------------------------------------------------------- checks --

def roundtrip(x, cand, interval, restart=-1, qmax=QMAX, shift=AVG_SHIFT):
    """Encode, decode, compare with the input and with the fast path."""
    keys = keyframe_mask(len(x), interval, restart)
    bits, _ = fast(x, cand, keys, qmax, shift)
    enc = PlainEncoder(cand, qmax, shift)
    dec = PlainDecoder(cand, qmax, shift)
    for t, sample in enumerate(x.tolist()):
        rtype, flags, payload, nbits = enc.encode(sample, bool(keys[t]))
        want = -1 if nbits is None else nbits
        if want != bits[t]:
            return "sample %d: plain %d bits, fast %d" % (t, want, bits[t])
        if nbits is not None:
            sent = (nbits + 7) // 8
            sent = RAW_BYTES if sent > MAX_CODED else sent
            if len(payload) != sent:
                return "sample %d: payload length %d, fast %d" % (
                    t, len(payload), sent)
        if dec.push(rtype, flags, payload) != sample:
            return "sample %d: decoded values differ" % t
    return None


def check_job(job):
    cand, name, x, interval, restart, qmax, shift = job
    try:
        err = roundtrip(x, cand, interval, restart, qmax, shift)
    except Damaged as exc:
        err = "decoder: %s" % exc
    label = "%s %s qmax=%d shift=%d" % (cand, name, qmax, shift)
    return label, len(x), err


# --------------------------------------------------------------------- data --

def load(data_dir):
    """Returns {dataset: (full array [samples, channels], list of views)}."""
    out = {}
    for name in DATASETS:
        with np.load(os.path.join(data_dir, name + ".npz")) as z:
            x = z["x"]
        if x.dtype != np.int16:
            raise SystemExit("%s: not int16" % name)
        ch = x.shape[0]
        if name == "cemhsey_s1_d1t1":
            assert ch == 320
            views = [x[0:128].T, x[128:256].T]
        elif name == "otb_hdsemg_vl":
            assert ch == 64 and x.shape[1] == 66560
            views = [np.concatenate((x[:, :33280], x[:, 33280:])).T]
        else:
            assert ch == 128
            views = [x.T]
        out[name] = (x.T, views)
    return out


DATA = None
PERM = np.random.default_rng(1).permutation(NCH)


def init_worker(data_dir):
    global DATA
    DATA = load(data_dir)


def measure(job):
    run, cand, name, interval, qmax, shift = job
    full, views = DATA[name]
    row = {"run": run, "candidate": cand, "dataset": name,
           "key_interval": interval, "qmax": qmax, "avg_shift": shift}
    if run == "study":
        x = full[:STUDY_SAMPLES]
        bits, esc = fast(x, cand, keyframe_mask(len(x), 0), qmax, shift)
        total = int(bits[1:].sum()) + 16 * x.shape[1]
        codes = (len(x) - 1) * x.shape[1]
        row.update(samples=len(x), channels=x.shape[1], views=1, keyframes=1,
                   fallbacks=None, fallback_share=None, payload_bytes=None,
                   record_bytes=None, payload_ratio=16.0 * x.size / total,
                   record_ratio=None, mean_coded_bytes=None,
                   max_coded_bytes=None, escape_share=esc / codes)
        return row
    samples = keyframes = fallbacks = payload = record = 0
    coded_bytes = coded_n = longest = esc_total = codes = near_key = 0
    for view in views:
        if run == "shuffled":
            view = view[:, PERM]
        keys = keyframe_mask(len(view), interval)
        bits, esc = fast(view, cand, keys, qmax, shift)
        length = (bits + 7) // 8
        over = ~keys & (length > MAX_CODED)
        coded = ~keys & ~over
        sent = np.where(coded, length, RAW_BYTES)
        samples += len(view)
        keyframes += int(keys.sum())
        fallbacks += int(over.sum())
        near_key += int((over & (np.arange(len(view)) % interval <= 8)).sum())
        payload += int(sent.sum())
        record += int((28 + 4 * ((sent + 3) // 4)).sum())
        coded_bytes += int(length[coded].sum())
        coded_n += int(coded.sum())
        longest = max(longest, int(length[~keys].max()))
        esc_total += esc
        codes += int((~keys).sum()) * NCH
    row.update(samples=samples, channels=NCH, views=len(views),
               keyframes=keyframes, fallbacks=fallbacks,
               fallback_share=fallbacks / samples,
               fallbacks_within_8_after_keyframe=near_key,
               payload_bytes=payload, record_bytes=record,
               payload_ratio=RAW_BYTES * samples / payload,
               record_ratio=284 * samples / record,
               mean_coded_bytes=coded_bytes / coded_n if coded_n else 0.0,
               max_coded_bytes=longest, escape_share=esc_total / codes)
    return row


# ------------------------------------------------------------------- report --

def means(rows):
    groups = {}
    for r in rows:
        key = (r["run"], r["candidate"], r["key_interval"], r["qmax"],
               r["avg_shift"])
        groups.setdefault(key, []).append(r)
    out = []
    for (run, cand, interval, qmax, shift), rs in groups.items():
        assert len(rs) == len(DATASETS)
        rec = None
        if rs[0]["record_ratio"] is not None:
            rec = sum(r["record_ratio"] for r in rs) / len(rs)
        out.append({"run": run, "candidate": cand, "key_interval": interval,
                    "qmax": qmax, "avg_shift": shift,
                    "payload_ratio": sum(r["payload_ratio"]
                                         for r in rs) / len(rs),
                    "record_ratio": rec})
    return out


def table(title, rows, mean_rows, coder=False):
    head = ["candidate"] + (["setting"] if coder else [])
    study = rows[0]["run"] == "study"
    for d in DATASETS:
        head.append(SHORT[d] + ("" if study else " (fallback)"))
    head += ["mean", "record mean", "below best"]
    if study:
        head = head[:-2] + ["below best"]
    lines = ["### " + title, "", "| " + " | ".join(head) + " |",
             "|" + "---|" * len(head)]
    best = max(m["payload_ratio"] for m in mean_rows)
    for m in mean_rows:
        sel = {r["dataset"]: r for r in rows
               if (r["candidate"], r["qmax"], r["avg_shift"]) ==
               (m["candidate"], m["qmax"], m["avg_shift"])}
        cells = [m["candidate"]]
        if coder:
            cells.append("limit %d, shift %d" % (m["qmax"], m["avg_shift"]))
        for d in DATASETS:
            r = sel[d]
            cell = "%.3f" % r["payload_ratio"]
            if not study:
                cell += " (%.1f%%)" % (100 * r["fallback_share"])
            cells.append(cell)
        cells.append("%.3f" % m["payload_ratio"])
        if not study:
            cells.append("%.3f" % m["record_ratio"])
        if coder:
            base = [b for b in mean_rows
                    if b["candidate"] == m["candidate"]
                    and (b["qmax"], b["avg_shift"]) == (QMAX, AVG_SHIFT)][0]
            cells.append("%+.1f%% vs default" % (
                100 * (m["payload_ratio"] / base["payload_ratio"] - 1)))
        else:
            cells.append("%.1f%%" % (100 * (1 - m["payload_ratio"] / best)))
        lines.append("| " + " | ".join(cells) + " |")
    if coder:
        lines[2] = lines[2].replace("below best", "change in mean")
    return "\n".join(lines) + "\n"


STUDY_ROWS = """\
Rows of the study (brief section 1), for comparison with the table above:

| codec in the study | capgmyo | cemhsey | hyser | otb | mean |
|---|---|---|---|---|---|
| delta + Rice | 1.275 | 1.678 | 1.309 | 1.757 | 1.505 |
| delta + Rice + neighbour | 1.290 | 1.882 | 1.452 | 2.041 | 1.666 |
| LMS4 + Rice + best partner, adaptive | 1.353 | 1.954 | 1.477 | 2.153 | 1.734 |
| best of any embeddable codec, per set | 1.364 | 1.972 | 1.497 | 2.195 | n/a |
"""

CAVEATS = """\
Caveats:

- cemhsey: two views, channels 0-127 and 128-255. Channels 256-319 are not used
  (except in the study comparison, which uses all 320).
- capgmyo and cemhsey were scaled to full range, which adds noise bits. The
  board's own ratio depends on its noise level in Intan counts and may be
  better or worse. Use these ratios to rank candidates, not to promise a rate.
- In these sets channel c-1 is mostly the electrode next to c. On the board that
  depends on the headstage and electrode wiring, which is not settled. The
  shuffled run shows what is lost if it is not true.
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--data", required=True, help="folder with the .npz files")
    ap.add_argument("--out", required=True, help="folder for the results")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    ap.add_argument("--check-samples", type=int, default=600)
    args = ap.parse_args()
    if args.check_samples < 600:
        raise SystemExit("--check-samples must be at least 600")
    os.makedirs(args.out, exist_ok=True)
    start = time.time()
    data = load(args.data)

    with multiprocessing.Pool(args.jobs, init_worker, (args.data,)) as pool:
        # 1. proof: real bytes, real decoder
        jobs = []
        for cand in CANDIDATES:
            for name in DATASETS:
                for i, view in enumerate(data[name][1]):
                    jobs.append((cand, "%s view %d" % (name, i),
                                 view[:args.check_samples], 256, -1,
                                 QMAX, AVG_SHIFT))
            for name, x, interval, restart in synthetic_cases(cand):
                jobs.append((cand, name, x, interval, restart,
                             QMAX, AVG_SHIFT))
        # the other coder settings are checked too, on one real slice each
        for cand in CANDIDATES:
            for qmax, shift in ((8, 4), (16, 4), (12, 3), (12, 5)):
                jobs.append((cand, "hyser short",
                             data["hyser_1dof_f1_s1"][1][0][:200], 64, -1,
                             qmax, shift))
        checked = 0
        for label, n, err in pool.imap_unordered(check_job, jobs):
            if err:
                print("CHECK FAILED: %s: %s" % (label, err), file=sys.stderr)
                pool.terminate()
                return 1
            checked += n
        print("checks passed: %d cases, %d samples, %.0f s"
              % (len(jobs), checked, time.time() - start), flush=True)

        # 2. main, shuffled and study runs
        jobs = [("main", c, d, k, QMAX, AVG_SHIFT) for k in KEY_INTERVALS
                for c in CANDIDATES for d in DATASETS]
        jobs += [("shuffled", c, d, 1024, QMAX, AVG_SHIFT)
                 for c in CANDIDATES for d in DATASETS]
        jobs += [("study", c, d, 0, QMAX, AVG_SHIFT)
                 for c in CANDIDATES for d in DATASETS]
        rows = pool.map(measure, jobs, chunksize=1)

        # 3. coder settings on K1, the best and the choice of the simple rule
        at = {m["candidate"]: m["payload_ratio"] for m in means(rows)
              if m["run"] == "main" and m["key_interval"] == 1024}
        best = max(at, key=at.get)
        first = next(c for c in CANDIDATES if 1 - at[c] / at[best] <= 0.030)
        lead = sorted({"K1", best, first})
        jobs = [("coder", c, d, 1024, q, s) for c in lead
                for q, s in ((12, 3), (12, 5), (8, 4), (16, 4))
                for d in DATASETS]
        rows += pool.map(measure, jobs, chunksize=1)
        for r in [r for r in rows if r["run"] == "main"
                  and r["key_interval"] == 1024 and r["candidate"] in lead]:
            rows.append(dict(r, run="coder"))

    too_good = [r for r in rows if r["payload_ratio"] > 6]
    if too_good:
        print("CHECK FAILED: ratio above 6: %r" % too_good[0], file=sys.stderr)
        return 1

    all_means = means(rows)

    def pick(run, interval=None):
        r = [x for x in rows if x["run"] == run
             and (interval is None or x["key_interval"] == interval)]
        m = [x for x in all_means if x["run"] == run
             and (interval is None or x["key_interval"] == interval)]
        m.sort(key=lambda x: (x["candidate"], x["avg_shift"] != AVG_SHIFT
                              or x["qmax"] != QMAX, x["qmax"], x["avg_shift"]))
        return r, m

    parts = []
    for k in KEY_INTERVALS:
        parts.append(table("Main, key_interval %d: payload ratio (share of raw "
                           "fallbacks)" % k, *pick("main", k)))
    parts.append(table("Shuffled channels, key_interval 1024", *pick("shuffled")))
    parts.append(table("Coder settings, key_interval 1024", *pick("coder"),
                       coder=True))
    parts.append(table("Against the study: first %d samples, set's own channel "
                       "count, bits only" % STUDY_SAMPLES, *pick("study")))
    parts.append(STUDY_ROWS)
    parts.append(CAVEATS)
    text = "\n".join(parts)

    result = {"format": 1,
              "checks": {"roundtrip_ok": True, "sizes_match": True,
                         "samples_checked": checked},
              "runs": rows, "means": all_means}
    with open(os.path.join(args.out, "codec_measure.json"), "w") as f:
        json.dump(result, f, indent=1)
        f.write("\n")
    with open(os.path.join(args.out, "codec_measure.md"), "w") as f:
        f.write(text)
    print(text)
    print("done in %.0f s" % (time.time() - start))
    return 0


if __name__ == "__main__":
    sys.exit(main())
