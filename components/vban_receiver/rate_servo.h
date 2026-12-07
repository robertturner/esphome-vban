#pragma once

// PI controller for the playback rate. No ESP-IDF dependencies.
//
// Plant: running the output u ppm slower than the sender makes the buffer
// fill grow at 1e-3 ms per second per ppm, so with e = fill - target,
//   de/dt = 1e-3 * (d - u)      (d = sender/receiver clock mismatch, ppm)
// i.e. a pure integrator. With u = Kp*e + Ki*integral(e) the closed loop is
//   e'' + 1e-3*Kp*e' + 1e-3*Ki*e = 0
// and choosing wn = 1/tau, zeta = 1 gives Kp = 2*wn/1e-3, Ki = wn^2/1e-3.
// For tau = 30 s: Kp = 66.7 ppm/ms, Ki = 1.11 ppm/(ms*s).
//
// There is deliberately no deadband on the error: with an integrating plant
// a deadband lets the fill wander anywhere inside the band. Callers may skip
// actuating changes below the clock's resolution instead.

namespace esphome {
namespace vban_receiver {

class RateServo {
 public:
  static constexpr float MS_PER_S_PER_PPM = 1e-3f;

  void configure(float time_constant_s, float max_ppm) {
    const float wn = 1.0f / time_constant_s;
    kp_ = 2.0f * wn / MS_PER_S_PER_PPM;
    ki_ = wn * wn / MS_PER_S_PER_PPM;
    max_ppm_ = max_ppm;
    integral_ = clamp_(integral_);
  }

  // err_ms = measured fill - target, averaged over a window of dt_s seconds.
  // Returns the rate correction in ppm (positive = play faster).
  float update(float err_ms, float dt_s) {
    const float p = kp_ * err_ms;
    const float i_new = clamp_(integral_ + ki_ * err_ms * dt_s);
    const float u_new = p + i_new;
    // Anti-windup: don't integrate further into saturation.
    const bool winding_up = (u_new > max_ppm_ && err_ms > 0.0f) || (u_new < -max_ppm_ && err_ms < 0.0f);
    if (!winding_up)
      integral_ = i_new;
    output_ = clamp_(p + integral_);
    return output_;
  }

  // The integral is the servo's estimate of the clock mismatch. It is kept
  // across stream restarts so a new stream starts at the right rate.
  float integral() const { return integral_; }
  float output() const { return output_; }
  float max_ppm() const { return max_ppm_; }
  float kp() const { return kp_; }
  float ki() const { return ki_; }

  // Start a new stream: no proportional history, keep the mismatch estimate.
  void restart() { output_ = integral_; }

 protected:
  float clamp_(float v) const { return v > max_ppm_ ? max_ppm_ : (v < -max_ppm_ ? -max_ppm_ : v); }

  float kp_{0};
  float ki_{0};
  float max_ppm_{200};
  float integral_{0};
  float output_{0};
};

}  // namespace vban_receiver
}  // namespace esphome
