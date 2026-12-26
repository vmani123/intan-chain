# Codec test vectors

Made-up data only. Written by `python3 tools/rev1/codec_ref.py vectors`; do not
edit. `... vectors --check` fails if a file differs. The codec is defined in
`docs/rev1/CODEC.md`. All files are hex text for `$readmemh`, one word a line.

One stream of 308 samples of 128 channels, `key_interval` 64. Before the first
sample the codec is as after reset.

| File | Word | Words | Content |
|---|---|---|---|
| `codec_counts.mem` | 32 bit | 3 | number of samples (308), `key_interval` (64), number of payload bytes (44204) |
| `codec_samples.mem` | 16 bit | 39424 | the input: word `128*s + c` is channel `c` of sample `s` |
| `codec_meta.mem` | 32 bit | 308 | what sample `s` must be sent as, see below |
| `codec_payload.mem` | 8 bit | 44204 | all expected payloads, one after the other, in payload byte order |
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
