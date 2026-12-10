// base_controller.h - Logic dieu khien 4 banh, khong phu thuoc phan cung.
// main.cpp lo phan cung (PCNT, PWM, UART); file nay lo: watchdog, gioi han gia toc,
// uoc luong van toc, PID, phat hien ket banh, dong goi StateMsg.
// Dung chung cho firmware ESP32 va chuong trinh gia lap tren PC (test/host/sim_esp32.cpp).
#pragma once
#include <math.h>
#include <stdint.h>

#include "mecanum_protocol.h"
#include "wheel_pid.h"

struct BaseConfig {
  float counts_per_rev = 2059.2f;
  float max_wheel_rads = 13.0f;
  float max_wheel_acc = 40.0f;     // rad/s^2, 0 = tat
  uint32_t cmd_timeout_ms = 300;
  uint32_t stall_time_ms = 1000;
  float vel_alpha = 0.5f;
};

class BaseController {
 public:
  static const int VEL_WIN = 4;

  void init(const BaseConfig& cfg, const PidGains& g, const int32_t counts[4], uint32_t t_us) {
    cfg_ = cfg;
    rad_per_count_ = 6.28318531f / cfg_.counts_per_rev;
    for (int i = 0; i < 4; ++i) {
      pid_[i].setGains(g);
      pid_[i].reset();
      est_[i].init(counts[i], t_us);
      target_[i] = sp_[i] = duty_[i] = 0.f;
      counts_[i] = counts[i];
      stall_ms_[i] = 0;
    }
  }

  void setTarget(const float w[4], uint32_t now_ms) {
    for (int i = 0; i < 4; ++i) {
      float v = w[i];
      if (!(v == v)) v = 0.f;  // NaN -> 0
      if (v > cfg_.max_wheel_rads) v = cfg_.max_wheel_rads;
      if (v < -cfg_.max_wheel_rads) v = -cfg_.max_wheel_rads;
      target_[i] = v;
    }
    last_cmd_ms_ = now_ms;
    have_cmd_ = true;
  }

  void setEnabled(bool en) {
    if (en == enabled_) return;
    enabled_ = en;
    for (int i = 0; i < 4; ++i) { pid_[i].reset(); sp_[i] = 0.f; target_[i] = 0.f; duty_[i] = 0.f; }
  }
  bool enabled() const { return enabled_; }

  void setGains(const PidGains& g) { for (int i = 0; i < 4; ++i) pid_[i].setGains(g); }

  // Sau khi phan cung da xoa bo dem encoder ve 0.
  void rebase(const int32_t counts[4], uint32_t t_us) {
    for (int i = 0; i < 4; ++i) { est_[i].init(counts[i], t_us); counts_[i] = counts[i]; }
  }

  // Goi moi chu ky dieu khien. counts: xung tich luy theo banh (da dao chieu). dt: giay.
  void step(const int32_t counts[4], uint32_t t_us, uint32_t now_ms, float dt, float duty_out[4]) {
    watchdog_ = !have_cmd_ || (uint32_t)(now_ms - last_cmd_ms_) > cfg_.cmd_timeout_ms;
    any_sat_ = false;
    any_stall_ = false;
    t_us_ = t_us;
    for (int i = 0; i < 4; ++i) {
      counts_[i] = counts[i];
      vel_[i] = est_[i].update(counts[i], t_us, rad_per_count_, cfg_.vel_alpha);
      float tgt = (enabled_ && !watchdog_) ? target_[i] : 0.f;
      // Gioi han gia toc setpoint
      if (cfg_.max_wheel_acc > 0.f) {
        float dmax = cfg_.max_wheel_acc * dt;
        float d = tgt - sp_[i];
        if (d > dmax) d = dmax;
        if (d < -dmax) d = -dmax;
        sp_[i] += d;
      } else {
        sp_[i] = tgt;
      }
      if (!enabled_) {
        duty_[i] = 0.f;
        pid_[i].reset();
        stall_ms_[i] = 0;
      } else {
        duty_[i] = pid_[i].update(sp_[i], vel_[i], dt);
        if (pid_[i].saturated()) any_sat_ = true;
        // Ket banh: dang bao hoa, setpoint dang ke, banh gan nhu dung yen
        if (pid_[i].saturated() && fabsf(sp_[i]) > 1.f && fabsf(vel_[i]) < 0.3f) {
          stall_ms_[i] += (uint32_t)(dt * 1000.f + 0.5f);
          if (stall_ms_[i] >= cfg_.stall_time_ms) any_stall_ = true;
        } else {
          stall_ms_[i] = 0;
        }
      }
      duty_out[i] = duty_[i];
    }
  }

  void fillState(mproto::StateMsg& s, bool imu_ok, uint32_t now_ms) {
    s.t_us = t_us_;
    for (int i = 0; i < 4; ++i) { s.enc[i] = counts_[i]; s.vel[i] = vel_[i]; s.duty[i] = duty_[i]; }
    uint8_t f = 0;
    if (enabled_) f |= mproto::FLAG_ENABLED;
    if (watchdog_) f |= mproto::FLAG_WATCHDOG;
    if (imu_ok) f |= mproto::FLAG_IMU_OK;
    if (any_sat_) f |= mproto::FLAG_SATURATED;
    if (any_stall_) f |= mproto::FLAG_STALL;
    s.flags = f;
    s.seq = seq_++;
    uint32_t age = have_cmd_ ? (uint32_t)(now_ms - last_cmd_ms_) : 65535u;
    s.cmd_age_ms = (uint16_t)(age > 65535u ? 65535u : age);
  }

  const float* velocity() const { return vel_; }
  const float* setpoint() const { return sp_; }

 private:
  BaseConfig cfg_;
  float rad_per_count_ = 0.f;
  WheelPid pid_[4];
  VelocityEstimator<VEL_WIN> est_[4];
  float target_[4] = {0, 0, 0, 0}, sp_[4] = {0, 0, 0, 0}, vel_[4] = {0, 0, 0, 0}, duty_[4] = {0, 0, 0, 0};
  int32_t counts_[4] = {0, 0, 0, 0};
  uint32_t stall_ms_[4] = {0, 0, 0, 0};
  uint32_t last_cmd_ms_ = 0, t_us_ = 0;
  bool have_cmd_ = false, enabled_ = false, watchdog_ = true, any_sat_ = false, any_stall_ = false;
  uint8_t seq_ = 0;
};
