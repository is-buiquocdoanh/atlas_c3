#include "motor_drv8874.h"
#include "config.h"

void Drv8874::begin(uint8_t pwm_pin, uint8_t dir_pin, uint8_t ledc_channel, bool invert) {
  pwm_ = pwm_pin;
  dir_ = dir_pin;
  ch_ = ledc_channel;
  inv_ = invert;
  max_ = (1u << PWM_BITS) - 1;
  pinMode(dir_, OUTPUT);
  digitalWrite(dir_, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pwm_, PWM_FREQ_HZ, PWM_BITS, ch_);
  ledcWrite(pwm_, 0);
#else
  ledcSetup(ch_, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(pwm_, ch_);
  ledcWrite(ch_, 0);
#endif
}

void Drv8874::set(float duty) {
  if (inv_) duty = -duty;
  if (duty > 1.f) duty = 1.f;
  if (duty < -1.f) duty = -1.f;
  digitalWrite(dir_, duty >= 0.f ? HIGH : LOW);
  uint32_t v = (uint32_t)(fabsf(duty) * (float)max_ + 0.5f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pwm_, v);
#else
  ledcWrite(ch_, v);
#endif
}
