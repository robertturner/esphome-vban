#!/usr/bin/env python3
"""Write a test WAV for latency measurements: short white-noise bursts with
new random content every burst, so cross-correlation has a single,
unambiguous peak. Play it (looped) through Voicemeeter so it goes out both
the PC soundcard and the VBAN stream.

    python tools/make_test_signal.py test_bursts.wav --minutes 10
"""
import argparse
import wave

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--rate', type=int, default=48000)
    ap.add_argument('--minutes', type=float, default=10.0)
    ap.add_argument('--period', type=float, default=0.5, help='seconds between bursts')
    ap.add_argument('--burst', type=float, default=0.1, help='burst length, seconds')
    ap.add_argument('--level-db', type=float, default=-12.0)
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()

    rng = np.random.default_rng(a.seed)
    n = int(a.minutes * 60 * a.rate)
    sig = np.zeros(n, dtype=np.float64)
    period = int(a.period * a.rate)
    blen = int(a.burst * a.rate)
    ramp = np.hanning(2 * int(0.002 * a.rate))
    half = len(ramp) // 2
    env = np.ones(blen)
    env[:half] = ramp[:half]
    env[-half:] = ramp[half:]
    amp = 10 ** (a.level_db / 20) / 3.0  # ~3 sigma below full scale
    for start in range(0, n - blen, period):
        sig[start:start + blen] = rng.standard_normal(blen) * env * amp
    pcm = np.clip(sig * 32767, -32768, 32767).astype('<i2')
    stereo = np.repeat(pcm[:, None], 2, axis=1)
    with wave.open(a.out, 'wb') as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(a.rate)
        w.writeframes(stereo.tobytes())
    print(f"wrote {a.out}: {a.minutes} min, {a.rate} Hz, burst {a.burst}s every {a.period}s")


if __name__ == '__main__':
    main()
