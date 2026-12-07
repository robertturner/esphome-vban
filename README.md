# esphome-vban

ESPHome component for receiving VBAN (UDP audio) on an ESP32. `vban_receiver` (network → I2S DAC) with a fixed,
drift-free latency.

## Installation

```yaml
external_components:
  - source: github://robertturner/esphome-vban
    components: [vban_receiver]
    refresh: 0s
```

Requires the ESP-IDF framework, **ESP-IDF 5.5 or newer** (`i2s_channel_tune_rate`). ESPHome 2026.10 uses 5.5.x;
`dump_config` logs the IDF version actually built.

## `vban_receiver`

Listens to a UDP port, filters by stream name, buffers the received PCM and plays it over I2S. The playback rate is
trimmed continuously so the buffer holds exactly `target_latency_ms`, independent of the sender's clock.

```yaml
vban_receiver:
  listen_port: 6980             # optional, defaults to 6980
  stream_name: "TTS1"           # 16 chars max. Optional. If empty or not defined then accepts any incoming stream
  idle_timeout_ms: 1500         # Disables output after timeout
  target_latency_ms: 60         # Buffer + DMA latency held by the rate servo
  servo_time_constant: 30s      # Optional, rate servo closed-loop time constant
  max_correction_ppm: 200       # Optional, rate servo limit
  update_interval: 10s          # Optional, how often the diagnostic sensors publish
  i2s_dout_pin: GPIO5
  i2s_lrclk_pin: GPIO17
  i2s_bclk_pin: GPIO33
  # i2s_mclk_pin: GPIO0         # Optional

sensor:
  - platform: vban_receiver
    sample_rate:
      name: "Sample Rate"
    buffer_fill:
      name: "VBAN Buffer Fill"
    rate_correction:
      name: "VBAN Rate Correction"
    underruns:
      name: "VBAN Underruns"
    overruns:
      name: "VBAN Overruns"
    packets_lost:
      name: "VBAN Packets Lost"

text_sensor:
  - platform: vban_receiver
    stream_name:
      name: "Stream Name"
    src_ip:
      name: "Source IP"

number:
  - platform: vban_receiver
    target_latency:
      name: "VBAN Target Latency"
      # restore_value: true        # Optional, default true: keep the last value set from HA across reboots
```

| Parameter             | Required | Default | Description                                                     |
|-----------------------|----------|---------|-----------------------------------------------------------------|
| `listen_port`         | ❌       | `6980`  | UDP listening port                                              |
| `stream_name`         | ❌       | —       | Stream to accept, or any (16 chars max)                         |
| `src_ip`              | ❌       | —       | Only accept packets from this address                           |
| `idle_timeout_ms`     | ❌       | `1500`  | Duration without packets before the output stops                |
| `target_latency_ms`   | ❌       | `60`    | Total latency held (ring buffer + 12 ms DMA), 40–300 ms         |
| `servo_time_constant` | ❌       | `30s`   | Rate servo time constant (5 s – 10 min); larger = smoother/slower |
| `max_correction_ppm`  | ❌       | `200`   | Rate servo correction limit                                     |
| `update_interval`     | ❌       | `10s`   | Publishing interval of the diagnostic sensors                   |
| `i2s_dout_pin`        | ✅       | —       | I2S DOUT pin                                                    |
| `i2s_lrclk_pin`       | ✅       | —       | I2S LRCLK pin                                                   |
| `i2s_bclk_pin`        | ✅       | —       | I2S BCLK pin                                                    |
| `i2s_mclk_pin`        | ❌       | —       | I2S MCLK pin                                                    |

### Target latency number

`target_latency` is a config entity (40–300 ms, 1 ms steps) for setting the target from Home Assistant. On boot it
starts from the last value set in HA, or from `target_latency_ms` if none was saved (or `restore_value: false`).
Changing it while a stream plays rebuilds the output: expect a gap of about the new target, an `Aligning` step,
and a fresh lock (about 30 s; the clock-mismatch estimate is kept).

### Sensors

| Sensor            | Unit | Meaning                                                                                   |
|-------------------|------|-------------------------------------------------------------------------------------------|
| `sample_rate`     | Hz   | Current stream rate (0 when idle)                                                          |
| `buffer_fill`     | ms   | Time-averaged ring + DMA latency over the last second; should sit at `target_latency_ms`  |
| `rate_correction` | ppm  | Output rate trim actually applied; positive = playing faster than nominal                |
| `underruns`       | —    | Times the buffer ran dry (output plays silence and re-buffers to target)                  |
| `overruns`        | —    | Packets dropped because the buffer was full                                                |
| `packets_lost`    | —    | Packets missing from the VBAN frame counter (replaced by silence)                         |

RAM: the ring buffer is `target + max(50 ms, target/2)` of 16-bit stereo, e.g. 21 KB at 48 kHz / 60 ms. It is
allocated in internal RAM when a stream starts.

Late packets: the DMA part (10 ms on average) gives no protection against stalls, only the ring does. A network
stall of up to about `target_latency_ms − 15 ms` plays through; a longer one underruns and re-buffers. At the
default 60 ms that is about 45 ms (in `tools/servo_sim.py`, a 45 ms stall plays through and a 50 ms stall
underruns). If your sender or network can deliver packets later than that, raise `target_latency_ms`.

## How it works

- **Ring buffer + ISR-fed DMA.** The socket task writes packets into a ring buffer. The I2S `on_sent` interrupt
  refills each DMA buffer (3 × 4 ms) the moment it finishes, so the DMA always holds the same amount of audio and
  everything variable is in the ring.
- **Fill measurement.** The ring level is integrated over time at every push and pop. Ring average + DMA gives
  the exact time-averaged latency, regardless of packet size, bursts, or how packets line up with DMA interrupts.
- **Start / re-buffer.** The output starts playing silence and switches to audio when the ring puts the first
  frame exactly at the target. After an underrun, a stream or sample-rate change, or a sender restart, it
  re-buffers the same way. The first measured second after each start steps the buffer by the residual (< half a
  packet burst), so the offset is the same on every start.
- **Rate servo.** Once a second a PI controller (critically damped, 30 s time constant, ±200 ppm, anti-windup,
  no error deadband) sets the I2S MCLK through `i2s_channel_tune_rate`. On the ESP32 the clock comes from the APLL
  (sub-ppm steps). The integral term, which is the sender/receiver clock mismatch, is kept across streams.
- **Lost packets** (VBAN frame-counter gaps) are replaced by silence so later audio keeps its place in time.
- **One stream at a time.** While a stream plays, packets with a different stream name or source address are
  ignored until it has been idle for `idle_timeout_ms`.

Logs (INFO) every 10 s while playing:

```
[vban_rx] fill 60.01 ms (err +0.01), rate +41.3 ppm (I +41.2), LOCKED, underruns 0, overruns 0, lost 0
```

Notes:

- The component holds an extra APLL reference while playing to work around an ESP-IDF 5.5/6.0 bug where
  `i2s_channel_tune_rate` momentarily drops the APLL refcount to zero, which asserts or power-cycles the APLL.
  If another peripheral also uses the APLL (e.g. Ethernet RMII clock *output* from the ESP32, `CLK_OUT` modes),
  the APLL cannot be retuned and the servo will log `i2s_channel_tune_rate` errors. `CLK_EXT_IN` (WT32-ETH01) is fine.
- Only the ESP's part of the path is fixed. The PC sender's own buffering (e.g. Voicemeeter's) is outside its
  control; see [TESTING.md](TESTING.md).

## Format audio supported

I2S sample rate automatically updated according to incoming VBAN stream:

- Sample rate : **up to 192 kHz**
- Format     : **PCM 16-bit signed**
- Channels   : **2 (stereo)**

## Tools

- `tools/servo_sim.py` — discrete-event model of the buffer and servo (no dependencies).
- `tools/make_test_signal.py`, `tools/measure_offset.py` — latency test signal and analysis (need numpy). See
  [TESTING.md](TESTING.md).
