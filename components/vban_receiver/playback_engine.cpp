#include "playback_engine.h"

#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#if SOC_CLK_APLL_SUPPORTED
#include <clk_ctrl_os.h>
#endif

#include <cmath>

#include <cstring>

#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 5, 0)
#error "vban_receiver needs ESP-IDF 5.5 or newer (i2s_channel_tune_rate)"
#endif

namespace esphome {
namespace vban_receiver {

static const char *const TAG = "vban_rx";

static constexpr uint32_t MAX_DMA_BUFFER_BYTES = 4092;  // DMA descriptor limit

bool PlaybackEngine::start(uint32_t sample_rate) {
  if (chan_ != nullptr)
    stop();

  rate_ = sample_rate;
  dma_frames_ = sample_rate * DMA_BUFFER_MS / 1000;
  if (dma_frames_ < 32)
    dma_frames_ = 32;
  if (dma_frames_ * BYTES_PER_FRAME > MAX_DMA_BUFFER_BYTES)
    dma_frames_ = MAX_DMA_BUFFER_BYTES / BYTES_PER_FRAME;

  const uint32_t dma_total = DMA_DESC_NUM * dma_frames_;
  target_frames_ = (uint32_t) ((uint64_t) sample_rate * target_ms_ / 1000);
  if (target_frames_ < dma_total + 2 * dma_frames_) {
    target_frames_ = dma_total + 2 * dma_frames_;
    ESP_LOGW(TAG, "target latency too small for the DMA queue, using %.1f ms", frames_to_ms(target_frames_));
  }
  // When buffering ends the ISR takes one DMA buffer from the ring while
  // DMA_DESC_NUM - 1 buffers are still queued ahead of it, so the first
  // audible frame then sits exactly target_frames_ from the output.
  resume_level_ = target_frames_ - (DMA_DESC_NUM - 1) * dma_frames_;

  // Headroom above target for network bursts before an overrun.
  uint32_t headroom = target_frames_ / 2;
  if (headroom < sample_rate / 20)
    headroom = sample_rate / 20;
  cap_ = target_frames_ + headroom;
  ring_ = (uint32_t *) heap_caps_malloc(cap_ * BYTES_PER_FRAME, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (ring_ == nullptr) {
    ESP_LOGE(TAG, "cannot allocate %u byte ring buffer", (unsigned) (cap_ * BYTES_PER_FRAME));
    return false;
  }

  wpos_ = rpos_ = 0;
  written_.store(0);
  read_.store(0);
  state_.store(STATE_BUFFERING);
  const int64_t now = esp_timer_get_time();
  portENTER_CRITICAL(&mux_);
  adjust_ = 0;
  lvl_integral_ = 0;
  lvl_t_ = now;
  lvl_last_ = 0;
  win_start_ = now;
  win_disturbed_ = true;
  portEXIT_CRITICAL(&mux_);

  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = DMA_DESC_NUM;
  chan_cfg.dma_frame_num = dma_frames_;
  chan_cfg.auto_clear_after_cb = false;   // the ISR writes every byte of every buffer
  chan_cfg.auto_clear_before_cb = false;
  esp_err_t err = i2s_new_channel(&chan_cfg, &chan_, nullptr);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "i2s_new_channel: %s", esp_err_to_name(err));
    chan_ = nullptr;
    stop();
    return false;
  }

  i2s_std_config_t std_cfg = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate),
      .slot_cfg = I2S_STD_MSB_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
      .gpio_cfg =
          {
              .mclk = pins_.mclk < 0 ? I2S_GPIO_UNUSED : (gpio_num_t) pins_.mclk,
              .bclk = pins_.bclk < 0 ? I2S_GPIO_UNUSED : (gpio_num_t) pins_.bclk,
              .ws = pins_.ws < 0 ? I2S_GPIO_UNUSED : (gpio_num_t) pins_.ws,
              .dout = pins_.dout < 0 ? I2S_GPIO_UNUSED : (gpio_num_t) pins_.dout,
              .din = I2S_GPIO_UNUSED,
              .invert_flags =
                  {
                      .mclk_inv = false,
                      .bclk_inv = false,
                      .ws_inv = false,
                  },
          },
  };
#if SOC_CLK_APLL_SUPPORTED
  std_cfg.clk_cfg.clk_src = I2S_CLK_SRC_APLL;
#endif
  std_cfg.slot_cfg.bit_shift = true;
  err = i2s_channel_init_std_mode(chan_, &std_cfg);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "i2s_channel_init_std_mode: %s", esp_err_to_name(err));
    stop();
    return false;
  }
#if SOC_CLK_APLL_SUPPORTED
  // Work around i2s_channel_tune_rate (IDF 5.5/6.0) releasing the APLL before
  // reprogramming it: as the only APLL user that drops the refcount to 0,
  // which trips an assert in periph_rtc_apll_freq_set() or, with asserts off,
  // powers the APLL down and up on every tune. Holding a second reference
  // keeps it at >= 1. Taken after init so init itself can still set the APLL
  // frequency (that is refused while two users hold it).
  periph_rtc_apll_acquire();
  apll_ref_held_ = true;
#endif

  i2s_tuning_info_t info = {};
  if (i2s_channel_tune_rate(chan_, nullptr, &info) == ESP_OK)
    origin_mclk_hz_ = (uint32_t) (info.curr_mclk_hz - info.delta_mclk_hz);
  else
    origin_mclk_hz_ = 0;

  i2s_event_callbacks_t cbs = {};
  cbs.on_sent = on_sent_isr_;
  err = i2s_channel_register_event_callback(chan_, &cbs, this);
  if (err == ESP_OK)
    err = i2s_channel_enable(chan_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "starting I2S: %s", esp_err_to_name(err));
    stop();
    return false;
  }

  ESP_LOGI(TAG, "Output started: %u Hz, MCLK %u Hz, target %u ms, DMA %u x %u frames, ring %u frames",
           (unsigned) sample_rate, (unsigned) origin_mclk_hz_, (unsigned) target_ms_, (unsigned) DMA_DESC_NUM,
           (unsigned) dma_frames_, (unsigned) cap_);
  return true;
}

void PlaybackEngine::stop() {
  if (chan_ != nullptr) {
    i2s_channel_disable(chan_);  // no ISR after this returns
    i2s_del_channel(chan_);
    chan_ = nullptr;
  }
#if SOC_CLK_APLL_SUPPORTED
  if (apll_ref_held_) {
    periph_rtc_apll_release();
    apll_ref_held_ = false;
  }
#endif
  origin_mclk_hz_ = 0;
  if (ring_ != nullptr) {
    heap_caps_free(ring_);
    ring_ = nullptr;
  }
  cap_ = 0;
}

void PlaybackEngine::write_ring_(const uint8_t *src, uint32_t frames) {
  uint32_t first = cap_ - wpos_;
  if (first > frames)
    first = frames;
  if (src != nullptr) {
    memcpy(ring_ + wpos_, src, first * BYTES_PER_FRAME);
    memcpy(ring_, src + first * BYTES_PER_FRAME, (frames - first) * BYTES_PER_FRAME);
  } else {
    memset(ring_ + wpos_, 0, first * BYTES_PER_FRAME);
    memset(ring_, 0, (frames - first) * BYTES_PER_FRAME);
  }
  wpos_ += frames;
  if (wpos_ >= cap_)
    wpos_ -= cap_;

  const int64_t now = esp_timer_get_time();
  portENTER_CRITICAL(&mux_);
  written_.store(written_.load(std::memory_order_relaxed) + frames, std::memory_order_release);
  account_locked_(now);
  portEXIT_CRITICAL(&mux_);
}

void PlaybackEngine::push(const uint8_t *pcm, uint32_t frames) {
  if (ring_ == nullptr || frames == 0)
    return;
  const uint32_t level = written_.load(std::memory_order_relaxed) - read_.load(std::memory_order_acquire);
  if (frames > cap_ - level) {
    // The sender is far ahead (burst, or the servo has not caught up): drop
    // this packet and pull the time-averaged fill back to the target.
    overruns_.store(overruns_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
    const uint32_t steady = target_frames_ - DMA_DESC_NUM * dma_frames_ + dma_frames_ / 2;
    request_adjust(level > steady ? (int32_t) (level - steady) : 0);
    return;
  }
  write_ring_(pcm, frames);
}

void PlaybackEngine::push_silence(uint32_t frames) {
  if (ring_ == nullptr)
    return;
  const uint32_t level = written_.load(std::memory_order_relaxed) - read_.load(std::memory_order_acquire);
  if (frames > cap_ - level)
    frames = cap_ - level;
  if (frames > 0)
    write_ring_(nullptr, frames);
}

void PlaybackEngine::request_adjust(int32_t frames) {
  portENTER_CRITICAL(&mux_);
  adjust_ = frames;
  win_disturbed_ = true;  // the step lands inside the current window: don't use it
  portEXIT_CRITICAL(&mux_);
}

bool PlaybackEngine::take_fill_window(float *fill_ms, float *window_s) {
  if (chan_ == nullptr)
    return false;
  const int64_t now = esp_timer_get_time();
  portENTER_CRITICAL(&mux_);
  account_locked_(now);
  const int64_t integral = lvl_integral_;
  const int64_t start = win_start_;
  const bool disturbed = win_disturbed_;
  lvl_integral_ = 0;
  win_start_ = now;
  win_disturbed_ = state_.load(std::memory_order_relaxed) != STATE_RUNNING;
  portEXIT_CRITICAL(&mux_);

  const int64_t dt = now - start;
  if (disturbed || dt < 200000)
    return false;
  // Between DMA interrupts the queued DMA audio drains from DMA_DESC_NUM to
  // DMA_DESC_NUM - 1 buffers, so its time average is DMA_DESC_NUM - 0.5.
  const double avg_ring = (double) integral / (double) dt;
  const double total = avg_ring + ((double) DMA_DESC_NUM - 0.5) * dma_frames_;
  *fill_ms = (float) (total * 1000.0 / rate_);
  *window_s = (float) (dt * 1e-6);
  return true;
}

bool PlaybackEngine::tune_ppm(float ppm, float limit_ppm, float *applied_ppm) {
  if (chan_ == nullptr || origin_mclk_hz_ == 0)
    return false;
  const double origin = origin_mclk_hz_;
  i2s_tuning_config_t cfg = {};
  cfg.tune_mode = I2S_TUNING_MODE_SET;
  cfg.tune_mclk_val = (int32_t) std::lround(origin * (1.0 + ppm * 1e-6));
  const int32_t limit = (int32_t) std::ceil(origin * limit_ppm * 1e-6) + 1;
  cfg.max_delta_mclk = limit;
  cfg.min_delta_mclk = -limit;
  i2s_tuning_info_t info = {};
  const esp_err_t err = i2s_channel_tune_rate(chan_, &cfg, &info);
  if (err != ESP_OK) {
    if (!tune_error_logged_)
      ESP_LOGE(TAG, "i2s_channel_tune_rate: %s; rate servo inactive", esp_err_to_name(err));
    tune_error_logged_ = true;
    return false;
  }
  *applied_ppm = (float) (info.delta_mclk_hz * 1e6 / origin);
  return true;
}

// ---- ISR side: everything below runs from the I2S interrupt and must be in IRAM.
// No out-of-line library calls other than ROM memcpy/memset and esp_timer.

void IRAM_ATTR PlaybackEngine::account_locked_(int64_t now_us) {
  const uint32_t lvl = written_.load(std::memory_order_relaxed) - read_.load(std::memory_order_relaxed);
  lvl_integral_ += (int64_t) lvl_last_ * (now_us - lvl_t_);
  lvl_t_ = now_us;
  lvl_last_ = lvl;
}

void IRAM_ATTR PlaybackEngine::drop_locked_(uint32_t frames) {
  rpos_ += frames;
  while (rpos_ >= cap_)
    rpos_ -= cap_;
  read_.store(read_.load(std::memory_order_relaxed) + frames, std::memory_order_release);
}

bool IRAM_ATTR PlaybackEngine::on_sent_isr_(i2s_chan_handle_t handle, i2s_event_data_t *event, void *user_ctx) {
  static_cast<PlaybackEngine *>(user_ctx)->fill_isr_((uint32_t *) event->dma_buf, event->size / BYTES_PER_FRAME);
  return false;
}

void IRAM_ATTR PlaybackEngine::fill_isr_(uint32_t *dst, uint32_t n) {
  const int64_t now = esp_timer_get_time();
  uint32_t pos = 0;

  portENTER_CRITICAL_ISR(&mux_);
  uint32_t level = written_.load(std::memory_order_acquire) - read_.load(std::memory_order_relaxed);
  uint32_t state = state_.load(std::memory_order_relaxed);

  if (state == STATE_BUFFERING && level >= resume_level_) {
    // Trim the excess so the first audible frame is exactly at the target.
    drop_locked_(level - resume_level_);
    level = resume_level_;
    adjust_ = 0;
    state = STATE_RUNNING;
    state_.store(STATE_RUNNING, std::memory_order_relaxed);
    resumes_.store(resumes_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
  }

  if (state == STATE_RUNNING) {
    if (adjust_ > 0) {
      const uint32_t d = (uint32_t) adjust_ < level ? (uint32_t) adjust_ : level;
      drop_locked_(d);
      level -= d;
      adjust_ -= (int32_t) d;
    } else if (adjust_ < 0) {
      const uint32_t k = (uint32_t) (-adjust_) < n ? (uint32_t) (-adjust_) : n;
      memset(dst, 0, k * BYTES_PER_FRAME);
      pos = k;
      adjust_ += (int32_t) k;
    }

    const uint32_t take = (n - pos) < level ? (n - pos) : level;
    const uint32_t first = (cap_ - rpos_) < take ? (cap_ - rpos_) : take;
    memcpy(dst + pos, ring_ + rpos_, first * BYTES_PER_FRAME);
    if (take > first)
      memcpy(dst + pos + first, ring_, (take - first) * BYTES_PER_FRAME);
    drop_locked_(take);
    pos += take;

    if (pos < n) {
      // Ran dry: play silence until the ring is back at the resume level.
      underruns_.store(underruns_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
      state = STATE_BUFFERING;
      state_.store(STATE_BUFFERING, std::memory_order_relaxed);
    }
  }

  if (state != STATE_RUNNING)
    win_disturbed_ = true;
  account_locked_(now);
  portEXIT_CRITICAL_ISR(&mux_);

  if (pos < n)
    memset(dst + pos, 0, (n - pos) * BYTES_PER_FRAME);
}

}  // namespace vban_receiver
}  // namespace esphome
