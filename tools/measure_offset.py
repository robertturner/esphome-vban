#!/usr/bin/env python3
"""Measure the delay of the ESP output relative to the PC soundcard output.

Record both outputs at the same time on ONE stereo ADC (so both channels
share a sample clock): reference (PC soundcard) on one channel, ESP DAC on
the other. Play tools/make_test_signal.py's bursts through Voicemeeter.

For each analysis window the channels are cross-correlated and the peak is
interpolated to a fraction of a sample. Prints a time series and a summary:
mean offset, spread, and drift (linear fit).

    python tools/measure_offset.py capture.wav                # ref = left
    python tools/measure_offset.py capture.wav --ref 1 --csv out.csv
    python tools/measure_offset.py capture.wav --skip 120     # ignore lock-in

Positive offset = ESP plays later than the PC soundcard.
"""
import argparse
import wave

import numpy as np


def read_wav(path):
    with wave.open(path, 'rb') as w:
        ch, width, rate, n = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        raw = w.readframes(n)
    if width == 2:
        data = np.frombuffer(raw, '<i2').astype(np.float64) / 32768
    elif width == 3:
        b = np.frombuffer(raw, np.uint8).reshape(-1, 3)
        v = (b[:, 0].astype(np.int32) | (b[:, 1].astype(np.int32) << 8) | (b[:, 2].astype(np.int32) << 16))
        v = np.where(v & 0x800000, v - 0x1000000, v)
        data = v.astype(np.float64) / 8388608
    elif width == 4:
        data = np.frombuffer(raw, '<i4').astype(np.float64) / 2147483648
    else:
        raise SystemExit(f"unsupported sample width {width}")
    return rate, data.reshape(-1, ch)


def delay(ref, sig, max_lag):
    """Delay of sig relative to ref in samples (sub-sample), and peak quality."""
    n = len(ref)
    size = 1 << int(np.ceil(np.log2(2 * n)))
    xc = np.fft.irfft(np.fft.rfft(sig, size) * np.conj(np.fft.rfft(ref, size)), size)
    lags = np.concatenate((xc[-max_lag:], xc[:max_lag + 1]))  # lag -max_lag .. +max_lag
    k = int(np.argmax(lags))
    if k == 0 or k == len(lags) - 1:
        return None, 0.0
    y0, y1, y2 = lags[k - 1], lags[k], lags[k + 1]
    frac = 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2) if (y0 - 2 * y1 + y2) != 0 else 0.0
    norm = np.sqrt(np.dot(ref, ref) * np.dot(sig, sig))
    return (k - max_lag) + frac, (y1 / norm if norm > 0 else 0.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('wav')
    ap.add_argument('--ref', type=int, default=0, help='channel holding the PC soundcard output')
    ap.add_argument('--window', type=float, default=2.0, help='seconds per measurement')
    ap.add_argument('--max-lag-ms', type=float, default=400.0)
    ap.add_argument('--min-quality', type=float, default=0.3)
    ap.add_argument('--skip', type=float, default=0.0, help='ignore the first N seconds')
    ap.add_argument('--csv')
    a = ap.parse_args()

    rate, data = read_wav(a.wav)
    if data.shape[1] < 2:
        raise SystemExit("need a stereo recording")
    ref, sig = data[:, a.ref], data[:, 1 - a.ref]
    win = int(a.window * rate)
    max_lag = int(a.max_lag_ms * rate / 1000)
    rows = []
    for start in range(int(a.skip * rate), len(ref) - win, win):
        d, q = delay(ref[start:start + win], sig[start:start + win], max_lag)
        if d is not None and q >= a.min_quality:
            rows.append((start / rate, d * 1000 / rate, q))

    if a.csv:
        with open(a.csv, 'w') as f:
            f.write('time_s,offset_ms,quality\n')
            for t, d, q in rows:
                f.write(f'{t:.2f},{d:.4f},{q:.3f}\n')
    if len(rows) < 3:
        raise SystemExit("too few valid windows: check levels, channel order and --max-lag-ms")

    t = np.array([r[0] for r in rows])
    d = np.array([r[1] for r in rows])
    slope, icept = np.polyfit(t, d, 1)
    for tt, dd in list(zip(t, d))[:: max(1, len(t) // 20)]:
        print(f"  t={tt:8.1f}s  offset {dd:8.3f} ms")
    print(f"\nwindows: {len(d)} over {t[-1] - t[0]:.0f} s (rate {rate} Hz)")
    print(f"offset mean {d.mean():.3f} ms, std {d.std():.3f} ms, min {d.min():.3f}, max {d.max():.3f}")
    print(f"drift (linear fit): {slope * 1800:+.3f} ms per 30 min ({slope * 1000:+.4f} ppm residual)")


if __name__ == '__main__':
    main()
