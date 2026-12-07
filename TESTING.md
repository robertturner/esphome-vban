# Testing the fixed-latency output

Goals:

1. The ESP's offset against the PC soundcard is **repeatable across restarts to ±1 ms**.
2. **No drift** over 30+ minutes.

## What is and isn't held fixed

The servo holds the ESP's own latency (packet arrival → DAC) at `target_latency_ms`. The offset you measure
against the PC soundcard also includes:

- the sender's buffering between its soundcard output and its VBAN output (Voicemeeter's buffer size and engine
  restarts can change this),
- network delay (sub-millisecond on a wired LAN),
- the DAC's own group delay (constant).

So test ESP repeatability by restarting the **stream or the ESP**, with the Voicemeeter audio engine left running.
Test Voicemeeter engine restarts separately; any change there is the sender's, not the ESP's.

## Setup

1. YAML: add the diagnostic sensors (see README) and keep `logger:` at the default `DEBUG` level or set `INFO`.
   Leave `servo_time_constant` and `max_correction_ppm` at their defaults for the first runs.
2. Test signal: `python tools/make_test_signal.py bursts.wav --minutes 60` (needs numpy). It writes 100 ms noise
   bursts every 0.5 s, with different noise in each burst, so the cross-correlation has one clear peak. Play it
   looped into a Voicemeeter bus that goes to both the PC soundcard (A1) and the VBAN outgoing stream.
3. Capture: record **both outputs on one stereo ADC** (a USB interface or a second soundcard, anything with a
   single sample clock):
   left = PC soundcard output, right = ESP DAC output. Record at 48 kHz or higher, 16 or 24 bit.
   Do not record the two outputs on different devices: their clocks would drift against each other.
4. Analysis: `python tools/measure_offset.py capture.wav --skip 150 --csv capture.csv` (`--ref 1` if the PC
   output is on the right). It prints the mean offset, its spread, and a linear drift fit.

## Expected logs

After the first packet:

```
[I][vban_rx]: Output started: 48000 Hz, MCLK 12288000 Hz, target 60 ms, DMA 3 x 192 frames, ring 5280 frames
[D][vban_rx]: Stream 'Stream1' started
[I][vban_rx]: Aligning: stepping buffer by -2.41 ms          <- ~2 s in, once per start (may be absent if < 0.5 ms)
[I][vban_rx]: fill 60.31 ms (err +0.31), rate +38.0 ppm (I +17.4), tracking, underruns 0, overruns 0, lost 0
...
[I][vban_rx]: Rate servo LOCKED: fill 60.02 ms, correction +41.1 ppm
[I][vban_rx]: fill 60.01 ms (err +0.01), rate +41.2 ppm (I +41.2), LOCKED, underruns 0, overruns 0, lost 0
```

When locked:

- `fill` within about ±0.1 ms of target (the lock threshold is 0.5 ms; it unlocks above 1 ms).
- `rate` steady within about ±1 ppm and equal to `I`. Its value is the PC/ESP clock mismatch: typically tens of
  ppm, the same on every start with the same PC, and it moves slowly with temperature.
- Time to lock: about 30 s if the mismatch is already known (stream restart without reboot); up to about 2 min from
  a reboot with a large (>100 ppm) mismatch, because the integral starts at 0.
- `underruns`, `overruns`, `lost` don't increase.

In Home Assistant, `VBAN Buffer Fill` is a flat line at the target and `VBAN Rate Correction` is a flat line at
the mismatch.

## Test 1: repeatability (±1 ms)

Repeat 10 times, with recording running the whole time:

1. Stop the VBAN stream in Voicemeeter for > `idle_timeout_ms` (log: `Stream idle`), then start it again.
   For 3 of the 10, reboot the ESP instead (this also clears the servo integral).
2. Wait for `Rate servo LOCKED`, then let it run 60 s.

Run `measure_offset.py` on each locked 60 s section (use `--skip` and cut the file, or the CSV time column).
**Pass:** max − min of the 10 mean offsets ≤ 2 ms (±1 ms). The model in `tools/servo_sim.py` predicts < 0.1 ms; if
you see several ms, look at the sender side first (see above).

## Test 2: drift (30+ min)

Record continuously for 45 min after lock. **Pass:** `drift (linear fit)` |value| < 0.5 ms per 30 min, std of the
offset < 0.2 ms, no steps in the CSV (except an `Aligning`/`Large error` step that is in the log). The ppm
residual line should be ≪ 1 ppm. For comparison, the old code drifted at the full clock mismatch (tens of
µs/s, i.e. tens of ms per 30 min) until it under- or overran.

## Test 3: disturbances

- Unplug the Ethernet cable for ~0.5 s (shorter than `idle_timeout_ms`). Expect `underruns` +1, re-buffer,
  `Aligning`, relock within about 30 s, and the **same** mean offset as before (±1 ms).
- Change the sample rate in Voicemeeter (48 → 44.1 kHz): `Restarting output: sample rate changed`, lock again.
- Restart the sender with the same stream name: `Restarting output: frame counter jumped (sender restarted)`.
- Change `VBAN Target Latency` in HA (e.g. 60 → 80 ms): `Restarting output: target latency changed to 80 ms`, a short
  gap, `Aligning`, lock within about 30 s, and the measured offset moves by the change (+20 ms ±1 ms). Set it back
  and the offset returns to its old value.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `rate` pinned at ±`max_correction_ppm`, fill slowly walking away | mismatch larger than the limit, or tuning not taking effect: look for an `i2s_channel_tune_rate` error at stream start |
| Repeated `Large error: stepping buffer` | sender bursts/jitter larger than ±5 ms; raise `target_latency_ms` |
| `overruns` increasing | bursts exceed the headroom above target; raise `target_latency_ms` |
| `underruns` increasing | network gaps longer than the buffer; raise `target_latency_ms` |
| fill oscillating around target with a period of minutes | should not happen with defaults; try `servo_time_constant: 60s` and report it |
| Repeatable on ESP restarts but not on Voicemeeter restarts | sender-side buffering, outside the ESP's control |

## Off-target model

`python tools/servo_sim.py --minutes 30` runs the same buffer/servo logic against bursty packets, jitter, packet
spikes and APLL quantisation, and measures the true per-frame latency. Use it before changing gains or thresholds.
