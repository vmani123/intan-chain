# Rev1 EMG codec

This is the bit-exact definition of the one codec Rev1 uses, for the live
stream and for the card. The Python reference (`tools/rev1/codec_ref.py`), the
FPGA module (`fast_codec`) and any PC decoder are built from this page. If one
of them disagrees with this page, find out which is wrong. Do not settle it by
changing the test.

In one line: predict each channel from its own last value plus 0, 1/2, 3/4 or
all of the step the channel before it just made, whichever has worked best
lately; write the error as an adaptive Rice code.

It is lossless, uses integers only, works on one 128-channel sample at a time,
and needs no multiplier and no divider. It was candidate K3 of
`briefs/C1.md`; section 10 says why it was chosen.

## 1. Terms

| Term | Meaning |
|---|---|
| sample | 128 values taken at one time, signed 16-bit, channels 0 to 127 |
| `x` | the value of the channel being coded |
| `c` | channel number. Channels are always coded in the order 0, 1, ... 127 |
| `P` | the prediction of `x` |
| `e`, `u` | the prediction error, signed; and the same error folded into an unsigned number |
| keyframe | a sample sent raw that also resets the codec state |
| fallback | a sample sent raw because its coded form is longer than 252 bytes |
| `a >> n` | arithmetic shift right: rounds towards minus infinity, so `-1 >> 1` is -1 |
| `bitlen(v)` | number of bits needed to write `v`: 0 for 0, 1 for 1, 3 for 4, 15 for 32767 |
| `clamp16(v)` | `v` limited to -32768 ... 32767 |
| `wrap16(v)` | the low 16 bits of `v`, read as a signed number |

## 2. State

Kept for each channel, from one sample to the next. 120 bits per channel.

| Name | Width | Value set by a keyframe | Meaning |
|---|---|---|---|
| `x1` | 16, signed | the keyframe's value of this channel | last value of this channel |
| `A` | 20, unsigned | 1024 | about 16 times the running mean of `u` |
| `cost[0]` | 21, unsigned | 64 | running error of prediction 0 |
| `cost[1]` | 21, unsigned | 64 | running error of prediction 1 |
| `cost[2]` | 21, unsigned | **0** | running error of prediction 2 |
| `cost[3]` | 21, unsigned | 64 | running error of prediction 3 |

Kept only while one sample is coded:

| Name | Width | Start of each sample | Meaning |
|---|---|---|---|
| `left` | 17, signed | 0 | the step (`x - x1`) of channel `c-1` in this same sample |

Kept for the whole stream: `count`, the number of coded samples since the last
keyframe (section 5).

## 3. Coding one channel

Do these steps for `c` = 0 to 127. Steps 1 to 5 use the state as the previous
sample left it. Nothing is changed before step 6.

**Step 1. Four predictions.** `left` is 0 for channel 0.

| j | `g[j]` | Width of `g[j]` |
|---|---|---|
| 0 | 0 | |
| 1 | `left >> 1` | 16 signed |
| 2 | `(3 * left) >> 2` | 17 signed (`3 * left` needs 19) |
| 3 | `left` | 17 signed |

`p[j] = clamp16(x1 + g[j])`. The sum needs 18 bits signed before the clamp.

**Step 2. Pick one.** `best` is the `j` with the smallest `cost[j]`. If several
are equal, the lowest `j` wins. `P = p[best]`.

**Step 3. Error.** `e = wrap16(x - P)`. The difference needs 17 bits. The wrap
loses nothing, because the decoder wraps too: `x = wrap16(P + e)`.

**Step 4. Fold.** `u = 2*e` if `e >= 0`, otherwise `u = -2*e - 1`. 16 bits
unsigned, 0 to 65535. So `e` = 0, -1, 1, -2 gives `u` = 0, 1, 2, 3.

**Step 5. Write the code.**

- `k = bitlen(A >> 5)`, 0 to 15.
- `q = u >> k`.
- If `q < 12`: write `q` zero bits, one 1 bit, then the low `k` bits of `u`.
  Length `q + 1 + k`, at most 24 bits.
- If `q >= 12` (**escape**): write 12 zero bits, then all 16 bits of `u`. There
  is no 1 bit between them. Length 28 bits.

**Step 6. Update the state.** Every right-hand side uses the old values.

- For **all four** `j`: `cost[j] = cost[j] + |x - p[j]| - (cost[j] >> 5)`.
  The difference is the true one: **not** wrapped. `|x - p[j]|` is 0 to 65535,
  16 bits unsigned.
- `A = A + u - (A >> 4)`.
- `left = x - x1` (true difference, 17 bits signed, not wrapped).
- `x1 = x`.

No update needs a limit. `A` can never pass 2^20 - 1: at that value `A >> 4` is
65535, as large as the largest `u`. In the same way `cost` can never pass
2^21 - 1. An implementation should not add saturation; it would never act.

Coder examples (`A` and `u` in, code and new `A` out):

| `A` | `k` | `u` | `q` | Code | New `A` |
|---|---|---|---|---|---|
| 1024 | 6 | 100 | 1 | `0 1 100100` | 1060 |
| 1024 | 6 | 0 | 0 | `1 000000` | 960 |
| 1024 | 6 | 767 | 11 | `00000000000 1 111111` | 1727 |
| 1024 | 6 | 768 | 12 | `000000000000 0000001100000000` | 1728 |
| 0 | 0 | 3 | 3 | `000 1` | 3 |

## 4. The payload

**COMPRESSED (type 2).** The 128 codes, channel 0 first, with nothing between
them.

- The first bit of the stream is bit 7 (the top bit) of payload byte 0. Bits go
  down to bit 0, then on to bit 7 of the next byte.
- Numbers inside a code are written most significant bit first.
- The last byte is filled up with zero bits. If the codes end exactly on a byte,
  nothing is added.
- `payload_len = ceil(bits / 8)`. This is the length before the record's own
  padding to a multiple of 4.
- There is no header, no length and no `k` in the payload.

**RAW16 (type 0).** 256 bytes: 128 values, channel 0 first, each low byte first.
Note that the byte order differs from the numbers inside a coded payload.

## 5. Which form a sample is sent in

For each sample that enters the codec:

1. If `count == 0`: it is a **keyframe**. Send RAW16. For every channel set the
   state to the keyframe values of section 2. The keyframe itself is not
   predicted, and it does not update `A` or the costs.
2. Otherwise run section 3 on all 128 channels, counting the bits. The state
   moves on, whatever happens next.
   - `payload_len <= 252`: send COMPRESSED.
   - `payload_len > 252`: **fallback**. Send RAW16.
3. If `count + 1 >= key_interval` then `count = 0`, else `count = count + 1`.

`key_interval` and `count` are 16 bits unsigned. `count + 1` is compared in 17
bits.

**One decision per sample.** `key_interval`, the codec enable and the keyframe
decision are latched once, when `emg_stage` accepts the sample, and hold for the
whole of that sample. A write in the middle of a pass takes effect on the next
sample. So the flags of a record always match the form it was sent in.

`count` is set to 0 by reset, by switching the codec on and by clearing the
counters. So the next sample is then a keyframe. With `key_interval` 0 or 1 every
sample is a keyframe. The reset value of `key_interval` is **256**.

**On a fallback the state ends up exactly as if the coded form had been sent.**
Every channel does steps 1 to 6 as usual; only the bits are thrown away. Do not
stop the pass when the count goes over 252 bytes, and do not reset anything.

Record flags (`DESIGN.md` section 3):

| Sample | `type` | bit 1, codec enabled | bit 2, KEYFRAME | `payload_len` |
|---|---|---|---|---|
| codec off | 0 | 0 | 0 | 256 |
| keyframe | 0 | 1 | 1 | 256 |
| fallback | 0 | 1 | 0 | 256 |
| coded | 2 | 1 | 0 | 16 to 252 |

A sample dropped by `emg_stage` (`emg_overruns`) must never enter the codec and
must not move `count`. The drop leaves no gap in `seq`, so a state that had moved
on would make the decoder wrong with no sign of it. Clearing the counters
restarts `seq`, so it must take effect between samples.

## 6. The decoder

It holds the same state as the coder, plus `valid` (starts false), `last_seq`
and `next_offset`. The caller checks the CRC before this point.

**Order.** Sort EMG records by the stream `offset` of the record
(`DESIGN.md` section 3), not by `seq`, and drop duplicates (same `offset`).
Clearing the counters restarts `seq` but not `offset`, so old and new records
with the same `seq` never replace each other. `offset` wraps at 2^32 bytes
(about two hours of raw records at 2,000 samples a second): compare two offsets
by their difference mod 2^32, read as signed. That is right while the two are
less than 2^31 bytes apart, so place each record relative to its neighbour, not
to the first one.

**An FPGA reset is a new stream.** `offset`, `seq` and `t_cap` all start again,
and the records do not always show it. The caller must keep records from before
and after a reset apart, and start a new decoder (`valid` = false) for the new
ones. On the card, a record from before a reset is in a different session; on
the live link, the program has to see the board restart.

**Records of other types** (SENSOR, TIME, STATUS) never reach the EMG decoder
and change nothing in it.

For each EMG record (`type` 0 or 2):

1. Set `valid` to false if any of these holds:
   - this is the first record;
   - `seq` is not `last_seq + 1` (mod 2^32);
   - `gap >= 284`, where `gap = (offset - next_offset) mod 2^32`. 284 is the
     size of a raw record.

   Then set `last_seq = seq` and
   `next_offset = (offset + 28 + payload_len rounded up to 4) mod 2^32`.

   The `gap` rule catches a counter clear whose keyframe was lost, also when
   `seq` happens to continue (one old record with `seq` 0, the new keyframe
   with `seq` 0 lost, then `seq` 1). A new stream begins with a raw keyframe,
   so losing it leaves a hole of at least 284 bytes, and every older record lies
   before that hole. The hole may hold records of other types; one of each
   comes to 176 bytes, so they do not trip the rule. An EMG sample dropped by
   `emg_stage` makes no hole, and costs nothing here. If EMG records stop for a
   while and other records go on, the rule can fire although nothing was lost.
   That errs on the safe side and costs at most one key interval.
2. **Damaged records.** The record is damaged if `n_ch` is not 128, or it is
   RAW16 with `payload_len` not 256, or it is COMPRESSED with `payload_len`
   outside 16 to 252, or it is COMPRESSED without bit 1 set and bit 2 clear.
   Give out nothing and set `valid` to false.
3. **RAW16**: the 128 values are the payload. Always give them out.
   - Bit 1 clear (codec off): set `valid` to false. Bit 2 means nothing without
     bit 1.
   - Bits 1 and 2 set (keyframe): set the state from the values, as in section
     2. Set `valid` to true.
   - Bit 1 set, bit 2 clear (fallback): if `valid`, run section 3 on the known
     `x` for every channel, writing no bits. If not `valid`, leave the state
     alone. `valid` does not change.
4. **COMPRESSED**: if not `valid`, give out nothing (the sample cannot be
   decoded until the missing records arrive). Otherwise set `left = 0`, start
   at the first bit and for `c` = 0 to 127:
   1. Work out `p[0..3]`, `best` and `P` (steps 1 and 2 of section 3) and
      `k = bitlen(A >> 5)`.
   2. Read bits until a 1 is read or 12 zeros have been read. Let `z` be the
      number of zeros.
   3. If `z < 12`: read `k` bits as a number `r`; `u = z * 2^k + r`.
      If `z = 12`: read 16 bits as `u`. There is no 1 bit to skip.
   4. If `u > 65535` the payload is damaged. The coder never makes this, but a
      damaged payload with a large `k` can.
   5. `e = u / 2` if `u` is even, `e = -(u + 1) / 2` if it is odd.
   6. `x = wrap16(P + e)`.
   7. Do step 6 of section 3 with this `x` and `u`.
5. After channel 127 fewer than 8 bits must be left, all zero. Running out of
   bits, or anything else left over, means a damaged payload.
6. After a damaged payload, give out nothing for this sample and set `valid` to
   false.

After a loss, decoding starts again at the next keyframe: at most
`key_interval` samples later, 128 ms at 2,000 samples a second. If the missing
records turn up later (backfill), the samples in between can be decoded then,
by feeding all records from the last keyframe before the hole in `offset` order.

A damaged payload can decode to wrong values without any sign. Only the CRC
catches that, so the check before the decoder is not optional.

## 7. Limits

| | Bytes |
|---|---|
| Shortest possible coded payload: 128 codes of 1 bit | 16 |
| First sample after a keyframe if nothing changed: 128 codes of 7 bits | 112 |
| Longest COMPRESSED payload ever sent | 252 |
| Longest the coder can produce before the check: 128 codes of 28 bits | 448 |

So the coded form **can** be longer than 252 bytes: noise that uses the full 16
bits cannot be made smaller, and a sudden jump on many channels costs up to 28
bits each. The rule in section 5 is what keeps the payload at 252 or less; the
coder does not do it by itself. 252 is the largest multiple of 4 below 256, so
a COMPRESSED record is always at least 4 bytes shorter than a raw one.

The bit counter must hold 3,584 (12 bits). Bytes past 252 must be counted, or
at least remembered as too long, but must not be written over good data.

## 8. Worked example

To keep it short this example has **4 channels instead of 128**. All values are
made up. Everything else is as defined above.

**Sample 0, keyframe:** `100, 200, -50, 0`. Sent raw. State of every channel:
`x1` = its value, `A` = 1024, costs = 64, 64, 0, 64.

**Sample 1:** `110, 209, 950, 3`. All channels have `k = bitlen(32) = 6`, and
`best` = 2 because `cost[2]` is 0.

| c | x | x1 | left | p[0..3] | P | e | u | q | Code |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 110 | 100 | 0 | 100, 100, 100, 100 | 100 | 10 | 20 | 0 | `1 010100` |
| 1 | 209 | 200 | 10 | 200, 205, 207, 210 | 207 | 2 | 4 | 0 | `1 000100` |
| 2 | 950 | -50 | 9 | -50, -46, -44, -41 | -44 | 994 | 1988 | 31 | `000000000000 0000011111000100` (escape) |
| 3 | 3 | 0 | 1000 | 0, 500, 750, 1000 | 750 | -747 | 1493 | 23 | `000000000000 0000010111010101` (escape) |

7 + 7 + 28 + 28 = 70 bits, so 9 bytes with 2 zero bits at the end:
`A9 10 00 01 F1 00 00 17 54`.

State afterwards:

| c | x1 | A | cost[0..3] |
|---|---|---|---|
| 0 | 110 | 1024 + 20 - 64 = 980 | 72, 72, 10, 72 |
| 1 | 209 | 1024 + 4 - 64 = 964 | 71, 66, 2, 63 |
| 2 | 950 | 1024 + 1988 - 64 = 2948 | 1062, 1058, 994, 1053 |
| 3 | 3 | 1024 + 1493 - 64 = 2453 | 65, 559, 747, 1059 |

One cost in full: channel 1, `j` = 0: 64 + |209 - 200| - (64 >> 5) =
64 + 9 - 2 = 71.

**Sample 2:** `125, 221, 960, 0`. Channel 3 has learned not to follow its
neighbour: its smallest cost is now `cost[0]`.

| c | x | left | best | P | e | u | k | Code |
|---|---|---|---|---|---|---|---|---|
| 0 | 125 | 0 | 2 | 110 | 15 | 30 | 5 | `1 11110` |
| 1 | 221 | 15 | 2 | 220 | 1 | 2 | 5 | `1 00010` |
| 2 | 960 | 12 | 2 | 959 | 1 | 2 | 7 | `1 0000010` |
| 3 | 0 | 10 | 0 | 3 | -3 | 5 | 7 | `1 0000101` |

28 bits, 4 bytes: `FA 28 28 50`. State afterwards:

| c | x1 | A | cost[0..3] |
|---|---|---|---|
| 0 | 125 | 949 | 85, 85, 25, 85 |
| 1 | 221 | 906 | 81, 69, 3, 65 |
| 2 | 960 | 2766 | 1039, 1029, 964, 1023 |
| 3 | 0 | 2305 | 66, 550, 734, 1039 |

**A full-size check.** 128 channels, all zero in every sample. The first sample
after the keyframe is 128 times `1000000`: 112 bytes, the 7 bytes
`81 02 04 08 10 20 40` repeated 16 times. If no other keyframe comes, sample 59
after the keyframe is the first that takes only 16 bytes, all `FF`.

## 9. Hardware plan

This is a plan. Nothing has been synthesised yet. The schedule below was tried
in a throw-away register-level Python model against the reference coder: 720
made-up samples, among them full-scale noise and full-scale steps. Bits, lengths
and state agreed on all of them.

**One channel every 6 clocks**, inside the budget of 8. A 3-bit phase counter
runs 0 to 5. One channel is finished with its state before the next is read, so
there are no hazards and no forwarding. Only the code register and the byte
packer run on into the next channel's 6 clocks.

| Clock | What is registered at the end of it |
|---|---|
| 0 | Read sample memory and state memory at address `c`. Read enable is high only in this clock, so both outputs then hold still through clock 5 |
| 1 | The winner of `cost[0]` and `cost[1]`, and of `cost[2]` and `cost[3]` (value and `j`); `k = bitlen(A >> 5)`; `g[1..3]` from the old `left`; then `left = x - x1`, for the next channel |
| 2 | `best`, from the two winners; `p[0..3] = clamp16(x1 + g[j])` |
| 3 | `r[j] = x - p[j]` for all four, 17 bits signed |
| 4 | `m[j] = abs(r[j])`, 16 bits; `u` from the low 16 bits of `r[best]` |
| 5 | Write the new state at address `c`. `q = u >> k` |
| 6 (= 0 of `c+1`) | Register the code: `value` and `length`, from `u`, `k`, `q` |
| 7 (= 1 of `c+1`) | Packer: `acc = (acc << length) \| value`, bits waiting `+= length`, total bits `+= length` |
| 8 to 11 (= 2 to 5 of `c+1`) | Packer: write one byte per clock while 8 or more bits are waiting |

The block RAM output has the longest delay of any source (no output register),
so clock 1 does only one compare on each of two paths; the final compare waits
for clock 2. `u` holds until clock 4 of the next channel and `k` until the end
of its clock 1, so clock 6 can still use both.

Details that make it small:

- `value` is only 17 bits: `u` on an escape, otherwise `2^k + (low k bits of u)`.
  `length` is 28, or `q + 1 + k`. The leading zeros need no logic: shifting `acc`
  by `length` makes them.
- `u` is `{e[14:0], 0}` XOR sixteen copies of `e[15]`.
- At most 7 bits wait when a code arrives, so `acc` needs 35 bits and at most 4
  bytes come out per channel. The packer needs 1 + 4 = 5 clocks: clocks 1 to 5
  of the next channel.
- No multiplier: `3 * left` is `left + (left << 1)`.

**Time per sample:** 128 x 6 = 768 clocks, then at most 7 to finish the last
code and empty the packer (the last part byte takes one clock): **at most 775
clocks, 8.1 us**. The budget is 1,024 and the shortest sample period is 5,880.

**Keyframe:** the same pass over the same addresses. Clock 5 writes
`x1 = x`, `A` = 1024, costs 64, 64, 0, 64 in place of the new state, and no code
goes to the packer. This is how the memory gets its first contents, so it never
needs clearing.

**Memories**

| Memory | Size | Use |
|---|---|---|
| State | 128 x 120 bits, one write port and one read port | `x1` [15:0], `A` [35:16], `cost[0]` [56:36], `cost[1]` [77:57], `cost[2]` [98:78], `cost[3]` [119:99]. Fits two 36-kbit block RAMs, each used 72 bits wide |
| Sample store | 2 x 128 x 16 bits | The ping-pong store `emg_stage` already has. Also the source of a RAW16 payload |
| Coded payload | 252 x 8 bits | Filled by the packer. Write only while the byte index is below 252. If `rec_mux` may still be reading one coded sample while the next is coded, this needs two halves too |

The record type is known only when the pass ends, so `s_req` is raised after it.
The codec therefore adds about 8 us before the record starts, and no waiting for
later samples.

**Where mistakes are likely.** Tests should aim at these: a tie between costs
(lowest `j`); the unwrapped difference in the costs beside the wrapped one in
`e`; negative `left` in the shifts; the missing 1 bit in an escape; `left` cleared
at the start of each sample; the state after a fallback; payloads of exactly 252
and 253 bytes.

**The test vectors** (`fpga/sim/vectors/rev1/`, described in the README there)
reach the top of the state range. Compare the final state as well as the
payloads: a cost field that is too narrow and wraps may show only there. The
reference and the vectors are checked with `codec_ref.py selftest` and
`codec_ref.py vectors --check`; always run both. They replace the class
interface and file layout sketched in sections 7.2 and 7.3 of `briefs/C1.md`.

## 10. Measurements and the choice

### How it was measured

`tools/rev1/codec_eval.py` (needs numpy and the recordings, which are not in the
repository) ran six candidates over four public recordings. Every sample counts:
keyframes, fallbacks and padding to whole bytes are in the ratios.

- **payload ratio** = 256 bytes / mean payload bytes.
- **record ratio** = 284 / mean record bytes, with the header, offset, CRC and
  the padding to 4 bytes. This is what the radio and the card see.
- **fallback** = share of samples sent raw for being over 252 bytes.

Checks: on parts of every recording and on made-up cases the script makes real
bytes, decodes them with a separate decoder and compares every value. For the
chosen codec, a second coder and decoder, written from the definition alone,
coded and decoded all four sets at full length at `key_interval` 256. Every coded
sample came back exact, and the payload bytes, record bytes and fallback
counts equalled the script's.

### The chosen codec

| Set | Payload ratio, 256 | Record ratio, 256 | Fallback, 256 | Payload ratio, 1024 | Payload ratio, 4096 |
|---|---|---|---|---|---|
| capgmyo | 1.311 | 1.264 | 1.2 % | 1.321 | 1.323 |
| cemhsey | 1.806 | 1.658 | 0.0 % | 1.814 | 1.816 |
| hyser | 1.410 | 1.346 | 1.0 % | 1.422 | 1.425 |
| otb | 1.994 | 1.799 | 0.0 % | 2.001 | 2.003 |
| **mean** | **1.630** | **1.517** | | 1.640 | 1.642 |

### Beside the earlier block codec

The study's block codecs were measured on the first 15,000 samples, with no
keyframes, padding, records or fallbacks. This table measures the chosen codec the
same way, so it must not be mixed with the one above.

| Codec | Look-ahead | capgmyo | cemhsey | hyser | otb | mean |
|---|---|---|---|---|---|---|
| **chosen codec** | none | 1.301 | 1.881 | 1.456 | 2.087 | 1.681 |
| block delta + Rice | 256-sample block | 1.275 | 1.678 | 1.309 | 1.757 | 1.505 |
| block delta + Rice + neighbour | 256-sample block, neighbour gain from the whole recording | 1.290 | 1.882 | 1.452 | 2.041 | 1.666 |
| block LMS4 + Rice + best partner, adaptive | 256-sample block | 1.353 | 1.954 | 1.477 | 2.153 | 1.734 |

So working sample by sample costs nothing against the study's simple block codec,
and 3.1 % against its adaptive one. Another set of figures that was passed around
for the block codec (1.255, 1.803, 1.401, 1.939) was not found in the study's
result files and is not used here.

### Why this one

Mean payload ratios at `key_interval` 1024:

| Candidate | Mean | Below the best | Mean, channels shuffled | Clocks, multipliers (estimate) |
|---|---|---|---|---|
| K1 previous value only | 1.472 | 12.1 % | 1.472 | 4, none |
| K2 fixed 7/8 of the neighbour's step | 1.624 | 3.04 % | 1.464 | 4, none |
| **K3 best of four neighbour gains** | **1.640** | **2.1 %** | **1.514** | **6 as planned here, none** |
| K4 three adaptive weights | 1.654 | 1.3 % | 1.533 | 4 to 6, up to 3 |
| K5 four adaptive weights | 1.667 | 0.5 % | 1.555 | 5 to 8, up to 4 |
| K6 four weights, scaled steps | 1.675 | 0.0 % | 1.564 | 6 to 7, 4 |

- The rule was: the simplest candidate within 3.0 % of the best. K1 is far
  outside. K3 is inside, and within 2.4 % of the best on every single set.
- K2 misses the limit by only 0.04 points, close enough that the simpler one
  would normally be taken. It is ruled out for another reason: with the channels
  shuffled it is worse than K1. It always trusts the neighbour, so a wiring
  order that does not follow the electrodes would make it do harm. K3 can turn
  the neighbour off.
- K4 to K6 gain at most 2.1 % more, for multipliers, weights that must be limited
  and more to verify. At `key_interval` 256 K4 and K5 are slightly worse than
  K3, because their weights start again at every keyframe.
- **Key interval 256**: its mean is 0.7 % below the mean at 4096, inside the
  1.0 % allowed. A lost live record then costs at most 256 samples.

### Fallbacks and the starting value of `A`

Almost all fallbacks come within 8 samples of a keyframe (capgmyo 296 of 301,
hyser 513 of 516). The cause is the starting `A` of 1024, which is low for loud
recordings. This was tested at `key_interval` 256:

| Starting `A` | capgmyo fallback | hyser fallback | otb ratio | mean ratio |
|---|---|---|---|---|
| **1024** | 1.20 % | 1.01 % | 1.994 | 1.630 |
| 2048 | 0.86 % | 0.41 % | 1.993 | 1.632 |
| 4096 | 0.37 % | 0.10 % | 1.985 | 1.632 |
| 8192 | 0.07 % | 0.01 % | 1.970 | 1.628 |

The gain is 0.1 %, below the 0.5 % set as the least worth a change, so 1024
stays. A fallback loses no data; it only saves nothing on that sample. Other
coder settings (escape after 8 or 16 zeros, faster or slower averaging) changed
the mean by 0.3 % or less at `key_interval` 1024.

### What these figures do not say

- **They are not a promise for this board.** The ratio depends on the noise in
  Intan counts. capgmyo and cemhsey were stretched to the full 16-bit range by
  the study, which adds noise bits. Use the figures to compare codecs.
- **Channel order matters.** In these sets channel `c-1` is mostly the electrode
  beside channel `c`. With shuffled channels the mean falls from 1.640 to 1.514.
  Repeat the measurement with recordings from the board once the electrode map is
  known.
- The otb set has 64 channels. Its two halves in time were put side by side to
  make 128, so channel 64 has no true neighbour there. Of cemhsey's 320 channels,
  0-127 and 128-255 were used as two recordings and the rest left out.
