#pragma once

#include <driver/i2s_std.h>
#include <freertos/FreeRTOS.h>
#include <esp_idf_version.h>

#include <atomic>
#include <cstdint>

namespace esphome {
namespace vban_receiver {

// Audio path: socket task -> ring buffer -> I2S DMA, for 16-bit stereo PCM.
//
// The I2S on_sent ISR refills each DMA buffer the moment it finishes, so the
// DMA always holds DMA_DESC_NUM buffers and its share of the latency is a
// constant. Everything variable lives in the ring, whose level is integrated
// over time to give an exact time-averaged fill, independent of how packet
// arrival lines up with DMA interrupts.
//
// Threads: push*(), take_fill_window(), start(), stop() and the rate tuning
// must all be called from the same task (the socket task). The ISR is the
// only consumer.
class PlaybackEngine {
 public:
  struct Pins {
    int dout{-1};
    int mclk{-1};
    int bclk{-1};
    int ws{-1};
  };

  static constexpr uint32_t DMA_DESC_NUM = 3;
  static constexpr uint32_t DMA_BUFFER_MS = 4;  // 3 x 4 ms = 12 ms of DMA (10 ms on average)
  static constexpr uint32_t BYTES_PER_FRAME = 4;  // 16-bit stereo

  void set_pins(const Pins &pins) { pins_ = pins; }
  void set_target_latency_ms(uint32_t ms) { target_ms_ = ms; }
  uint32_t target_latency_ms() const { return target_ms_; }

  // Creates the I2S channel and starts it playing silence. Audio starts once
  // the ring holds enough to put the first frame exactly at the target latency.
  bool start(uint32_t sample_rate);
  void stop();
  bool running() const { return chan_ != nullptr; }
  uint32_t sample_rate() const { return rate_; }

  // Producer side. Frames are interleaved L/R int16, as in the VBAN payload.
  void push(const uint8_t *pcm, uint32_t frames);
  void push_silence(uint32_t frames);

  // Ask the ISR to drop (frames > 0) or insert silence (frames < 0) so the
  // time-averaged fill moves by that many frames. Replaces any pending request.
  void request_adjust(int32_t frames);

  // Closes the current measurement window. On success, *fill_ms is the
  // time-averaged total latency (ring + DMA) over the window. Returns false if
  // the window is too short or the output was rebuffering during it.
  bool take_fill_window(float *fill_ms, float *window_s);

  bool buffering() const { return state_.load(std::memory_order_relaxed) != STATE_RUNNING; }
  uint32_t underruns() const { return underruns_.load(std::memory_order_relaxed); }
  uint32_t overruns() const { return overruns_.load(std::memory_order_relaxed); }
  // Counts every switch from buffering to playing (initial start and after underruns).
  uint32_t resumes() const { return resumes_.load(std::memory_order_relaxed); }
  uint32_t frames_per_ms() const { return rate_ / 1000; }
  float frames_to_ms(float frames) const { return rate_ ? frames * 1000.0f / (float) rate_ : 0.0f; }

  // Trims the output rate by ppm (positive = faster) via i2s_channel_tune_rate.
  // *applied_ppm is what the clock tree actually delivered.
  bool tune_ppm(float ppm, float limit_ppm, float *applied_ppm);

 protected:
  enum State : uint32_t { STATE_BUFFERING = 0, STATE_RUNNING = 1 };

  static bool on_sent_isr_(i2s_chan_handle_t handle, i2s_event_data_t *event, void *user_ctx);
  void fill_isr_(uint32_t *dst, uint32_t frames);
  void drop_locked_(uint32_t frames);
  void account_locked_(int64_t now_us);
  void write_ring_(const uint8_t *src, uint32_t frames);

  Pins pins_;
  uint32_t target_ms_{60};
  uint32_t rate_{0};
  i2s_chan_handle_t chan_{nullptr};
  bool apll_ref_held_{false};
  uint32_t origin_mclk_hz_{0};
  bool tune_error_logged_{false};

  // Ring. written_/read_ are free-running frame counters (single writer each);
  // wpos_ is producer-owned, rpos_ ISR-owned.
  uint32_t *ring_{nullptr};
  uint32_t cap_{0};
  uint32_t wpos_{0};
  uint32_t rpos_{0};
  std::atomic<uint32_t> written_{0};
  std::atomic<uint32_t> read_{0};

  uint32_t dma_frames_{0};       // frames per DMA buffer
  uint32_t target_frames_{0};    // target total latency, in frames
  uint32_t resume_level_{0};     // ring level at which buffering ends

  std::atomic<uint32_t> state_{STATE_BUFFERING};
  std::atomic<uint32_t> underruns_{0};
  std::atomic<uint32_t> overruns_{0};
  std::atomic<uint32_t> resumes_{0};

  // Guarded by mux_ (shared with the ISR).
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  int32_t adjust_{0};
  int64_t lvl_integral_{0};   // sum of level * dt, frames * us
  int64_t lvl_t_{0};
  uint32_t lvl_last_{0};
  int64_t win_start_{0};
  bool win_disturbed_{true};
};

}  // namespace vban_receiver
}  // namespace esphome
