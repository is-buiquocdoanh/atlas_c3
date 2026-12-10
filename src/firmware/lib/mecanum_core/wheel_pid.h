// wheel_pid.h - PID van toc cho 1 banh + bo uoc luong van toc tu encoder.
// Khong phu thuoc Arduino -> chay duoc unit test tren PC (firmware/test/host).
#pragma once
#include <math.h>
#include <stdint.h>

struct PidGains {
  float kp = 0.02f;     // duty / (rad/s)
  float ki = 0.15f;     // duty / (rad)
  float kd = 0.0f;      // duty / (rad/s^2)
  float kff = 0.045f;   // feedforward: duty / (rad/s). ~ max_duty / van toc khong tai o max_duty
  float max_duty = 0.6f;// gioi han |duty|. Dong co 12 V chay tu pin 5S (18-21 V) -> <= 12/21 = 0.57
};

class WheelPid {
 public:
  void setGains(const PidGains& g) { g_ = g; }
  const PidGains& gains() const { return g_; }
  void reset() { integ_ = 0.f; prev_meas_ = 0.f; out_ = 0.f; saturated_ = false; }

  // sp, meas: rad/s. dt: s. Tra ve duty trong [-max_duty, max_duty].
  float update(float sp, float meas, float dt) {
    if (dt <= 0.f) return out_;
    // Dat 0 va banh gan dung yen -> tat han, xoa tich phan (tranh dong co "u u" khi dung)
    if (fabsf(sp) < 1e-3f && fabsf(meas) < 0.3f) {
      reset();
      return 0.f;
    }
    float err = sp - meas;
    float d_meas = (meas - prev_meas_) / dt;  // dao ham tren phep do -> khong bi giat khi doi setpoint
    prev_meas_ = meas;

    float unsat = g_.kff * sp + g_.kp * err + integ_ - g_.kd * d_meas;
    // Anti-windup kieu "conditional integration": chi tich phan khi khong bao hoa
    // hoac khi sai so dang keo output ra khoi vung bao hoa.
    bool sat_hi = unsat >= g_.max_duty, sat_lo = unsat <= -g_.max_duty;
    if (!((sat_hi && err > 0.f) || (sat_lo && err < 0.f))) {
      integ_ += g_.ki * err * dt;
      float lim = g_.max_duty;  // tich phan khong vuot qua max_duty
      if (integ_ > lim) integ_ = lim;
      if (integ_ < -lim) integ_ = -lim;
    }
    float out = g_.kff * sp + g_.kp * err + integ_ - g_.kd * d_meas;
    saturated_ = false;
    if (out > g_.max_duty) { out = g_.max_duty; saturated_ = true; }
    if (out < -g_.max_duty) { out = -g_.max_duty; saturated_ = true; }
    out_ = out;
    return out;
  }
  bool saturated() const { return saturated_; }
  float integral() const { return integ_; }

 private:
  PidGains g_;
  float integ_ = 0.f, prev_meas_ = 0.f, out_ = 0.f;
  bool saturated_ = false;
};

// Uoc luong van toc: hieu so xung tren cua so N mau (giam luong tu hoa) + loc thong thap.
// Voi 2059 xung/vong va chu ky 5 ms: 1 xung/5 ms = 0.61 rad/s -> rat tho.
// Cua so 4 mau (20 ms) -> 0.15 rad/s/xung, sau do loc EMA.
template <int N>
class VelocityEstimator {
 public:
  void init(int32_t count, uint32_t t_us) {
    for (int i = 0; i < N; ++i) { c_[i] = count; t_[i] = t_us; }
    head_ = 0; vel_ = 0.f;
  }
  // rad_per_count = 2*pi / counts_per_rev. alpha: he so EMA (0..1], 1 = khong loc.
  float update(int32_t count, uint32_t t_us, float rad_per_count, float alpha) {
    int oldest = (head_ + 1) % N;
    head_ = oldest;  // vi tri cu nhat se bi ghi de bang mau moi
    int32_t dc = count - c_[oldest];
    uint32_t dt_us = t_us - t_[oldest];  // tu xu ly tran micros()
    c_[oldest] = count; t_[oldest] = t_us;
    if (dt_us == 0) return vel_;
    float raw = (float)dc * rad_per_count / ((float)dt_us * 1e-6f);
    vel_ += alpha * (raw - vel_);
    return vel_;
  }
  float value() const { return vel_; }

 private:
  int32_t c_[N];
  uint32_t t_[N];
  int head_ = 0;
  float vel_ = 0.f;
};
