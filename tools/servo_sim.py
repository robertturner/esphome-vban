#!/usr/bin/env python3
"""Discrete-event model of the vban_receiver playback path and rate servo.

Mirrors playback_engine.cpp (ring, ISR refill, buffering/resume, adjust),
rate_servo.h (PI), and VBANReceiver::servo_step_ (align/step/lock), so the
control law can be checked off-target. It is a model, not the C++ itself:
keep the constants in sync when changing either.

Measures true per-frame latency (packet arrival -> DAC) and reports, for
each simulated run, the mean latency after lock and its drift.

    python tools/servo_sim.py               # default scenario set
    python tools/servo_sim.py --minutes 30 --runs 10
"""
import argparse
import heapq
import math
import random

FS = 48000
DESC = 3
F = FS * 4 // 1000            # frames per DMA buffer
TARGET_MS = 60
TAU = 30.0
MAX_PPM = 200.0
APLL_STEP_PPM = 0.4           # tune resolution
ALIGN_MS, STEP_MS, STEP_WIN = 0.5, 5.0, 3
LOCK_MS, UNLOCK_MS, LOCK_WIN = 0.5, 1.0, 30
ACT_PPM = 0.1


class Servo:
    def __init__(self):
        wn = 1.0 / TAU
        self.kp = 2 * wn / 1e-3
        self.ki = wn * wn / 1e-3
        self.i = 0.0

    def clamp(self, v):
        return max(-MAX_PPM, min(MAX_PPM, v))

    def update(self, e, dt):
        p = self.kp * e
        i_new = self.clamp(self.i + self.ki * e * dt)
        u = p + i_new
        if not ((u > MAX_PPM and e > 0) or (u < -MAX_PPM and e < 0)):
            self.i = i_new
        return self.clamp(p + self.i)


def run(mismatch_ppm, seed, minutes, pkt=256, burst=2, jitter_ms=0.15, spike_every_s=0.0,
        spike_ms=0.0, servo=None, verbose=False):
    rng = random.Random(seed)
    servo = servo or Servo()
    target = FS * TARGET_MS // 1000
    resume = target - (DESC - 1) * F
    cap = target + max(target // 2, FS // 20)

    # state
    written = read = 0
    buffering = True
    adjust = 0
    u_applied = round(servo.i / APLL_STEP_PPM) * APLL_STEP_PPM
    last_cmd = servo.i
    integ = 0.0
    lvl_last = 0
    lvl_t = 0.0
    win_start = 0.0
    win_disturbed = True
    resumes = 0
    seen_resumes = 0
    align = True
    big = 0
    skip = 0
    lock_n = 0
    locked = False
    lock_time = None
    underruns = overruns = 0
    arrivals = {}            # first frame index of packet -> arrival time
    lat = []                 # (time, latency_ms)
    steps = []

    def account(t):
        nonlocal integ, lvl_last, lvl_t
        integ += lvl_last * (t - lvl_t)
        lvl_t = t
        lvl_last = written - read

    # sender clock: burst of `burst` packets every burst*pkt frames of sender time
    send_period = burst * pkt / (FS * (1 + mismatch_ppm * 1e-6))
    t_end = minutes * 60.0
    events = []
    t0 = rng.uniform(0, send_period)
    heapq.heappush(events, (t0, 0, 'send', 0))
    heapq.heappush(events, (rng.uniform(0, F / FS), 1, 'eof', 0))
    heapq.heappush(events, (1.0 + rng.uniform(0, 0.05), 2, 'tick', 0))
    seq = 3
    next_spike = spike_every_s if spike_every_s else None

    while events:
        t, _, kind, arg = heapq.heappop(events)
        if t > t_end:
            break
        if kind == 'send':
            # spike = network stall: everything sent during the stall arrives when it ends
            stall_end = None
            if next_spike is not None and t >= next_spike:
                if t < next_spike + spike_ms * 1e-3:
                    stall_end = next_spike + spike_ms * 1e-3
                else:
                    next_spike += spike_every_s
            for b in range(burst):
                d = 0.0003 + rng.expovariate(1.0 / (jitter_ms * 1e-3))
                ta = t + d + b * 20e-6
                if stall_end is not None:
                    ta = max(ta, stall_end + b * 20e-6)
                heapq.heappush(events, (ta, seq, 'arrive', pkt)); seq += 1
            heapq.heappush(events, (t + send_period, seq, 'send', 0)); seq += 1
        elif kind == 'arrive':
            level = written - read
            if arg > cap - level:
                overruns += 1
                steady = target - DESC * F + F // 2
                adjust = level - steady if level > steady else 0
                win_disturbed = True
                continue
            arrivals[written + arg // 2] = t   # middle frame = mean frame latency
            written += arg
            account(t)
        elif kind == 'eof':
            tbuf = F / (FS * (1 + u_applied * 1e-6))
            level = written - read
            pos = 0
            if buffering and level >= resume:
                read += level - resume
                level = resume
                adjust = 0
                buffering = False
                resumes += 1
            if not buffering:
                if adjust > 0:
                    dd = min(adjust, level); read += dd; level -= dd; adjust -= dd
                elif adjust < 0:
                    k = min(-adjust, F); pos = k; adjust += k
                take = min(F - pos, level)
                # latency of packet-start frames played in this buffer
                for idx in range(read, read + take):
                    if idx in arrivals:
                        play = t + (DESC - 1) * tbuf + (pos + idx - read) * tbuf / F
                        lat.append((t, (play - arrivals.pop(idx)) * 1000))
                read += take
                pos += take
                if pos < F:
                    underruns += 1
                    buffering = True
            if buffering:
                win_disturbed = True
            account(t)
            heapq.heappush(events, (t + tbuf, seq, 'eof', 0)); seq += 1
        elif kind == 'tick':
            heapq.heappush(events, (t + 1.0, seq, 'tick', 0)); seq += 1
            if resumes != seen_resumes:
                seen_resumes = resumes; align = True; locked = False; lock_n = 0
            account(t)
            dt = t - win_start
            disturbed = win_disturbed
            avg = integ / dt if dt > 0 else 0
            integ = 0.0; win_start = t; win_disturbed = buffering
            if disturbed or dt < 0.2:
                continue
            if skip:
                skip -= 1
                continue
            fill_ms = (avg + (DESC - 0.5) * F) * 1000 / FS
            e = fill_ms - TARGET_MS
            big = big + 1 if abs(e) > STEP_MS else 0
            if (align and abs(e) > ALIGN_MS) or big >= STEP_WIN:
                adjust = int(round(e * FS / 1000))
                steps.append((round(t, 1), round(-e, 2)))
                align = False; big = 0; win_disturbed = True
                continue
            align = False
            u = servo.update(e, dt)
            if abs(u - last_cmd) >= ACT_PPM:
                u_applied = round(u / APLL_STEP_PPM) * APLL_STEP_PPM
                last_cmd = u
            if abs(e) < LOCK_MS:
                lock_n += 1
                if lock_n >= LOCK_WIN and not locked:
                    locked = True
                    lock_time = lock_time or t
            else:
                lock_n = 0
                if abs(e) > UNLOCK_MS:
                    locked = False
            if verbose and int(t) % 30 == 0:
                print(f"  t={t:6.0f}s fill={fill_ms:7.2f} err={e:+6.2f} u={u_applied:+7.1f} I={servo.i:+7.1f}")

    return dict(lat=lat, lock_time=lock_time, steps=steps, underruns=underruns, overruns=overruns,
                integral=servo.i, servo=servo)


def summarize(name, r, minutes):
    lat = r['lat']
    after = [l for (t, l) in lat if r['lock_time'] and t >= r['lock_time']]
    if not after:
        print(f"{name}: never locked; steps={r['steps']}")
        return None
    mean = sum(after) / len(after)
    # drift: mean latency in first vs last 5 minutes after lock
    t_lock = r['lock_time']
    first = [l for (t, l) in lat if t_lock <= t < t_lock + 300]
    last = [l for (t, l) in lat if t >= minutes * 60 - 300]
    drift = (sum(last) / len(last) - sum(first) / len(first)) if first and last else float('nan')
    print(f"{name}: lock@{t_lock:5.0f}s  mean latency {mean:7.3f} ms  drift {drift:+.3f} ms  "
          f"I={r['integral']:+6.1f} ppm  steps={r['steps']}  under={r['underruns']} over={r['overruns']}")
    return mean


def main():
    global TARGET_MS
    ap = argparse.ArgumentParser()
    ap.add_argument('--minutes', type=float, default=30)
    ap.add_argument('--runs', type=int, default=6)
    ap.add_argument('--verbose', action='store_true')
    ap.add_argument('--target', type=int, default=TARGET_MS, help='target_latency_ms')
    ap.add_argument('--stall-ms', type=float, default=15.0, help='network stall length in the stall scenario')
    a = ap.parse_args()
    TARGET_MS = a.target

    print(f"Kp={Servo().kp:.1f} ppm/ms  Ki={Servo().ki:.3f} ppm/(ms*s)  target {TARGET_MS} ms\n")
    print("Repeatability across restarts (random phase/jitter, +73 ppm mismatch, fresh servo):")
    means = []
    for s in range(a.runs):
        m = summarize(f"  run {s}", run(73.0, s, a.minutes, verbose=a.verbose), a.minutes)
        if m is not None:
            means.append(m)
    if means:
        print(f"  spread of mean latency: {max(means) - min(means):.3f} ms\n")

    print("Mismatch range, Voicemeeter-style 2x256 bursts:")
    for ppm in (-150.0, -20.0, 0.0, 20.0, 150.0):
        summarize(f"  {ppm:+6.0f} ppm", run(ppm, 100, a.minutes / 2), a.minutes / 2)
    print(f"\nSingle 256-frame packets, 1 ms jitter, {a.stall_ms:g} ms network stall every 60 s:")
    summarize("  +50 ppm", run(50.0, 7, a.minutes, burst=1, jitter_ms=1.0, spike_every_s=60, spike_ms=a.stall_ms),
              a.minutes)
    print("\nWarm restart (servo integral carried over from previous stream):")
    sv = Servo()
    run(90.0, 1, 10, servo=sv)
    summarize("  restart", run(90.0, 2, 10, servo=sv), 10)


if __name__ == '__main__':
    main()
