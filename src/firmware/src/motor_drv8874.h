// motor_drv8874.h - Dieu khien DRV8874 o che do PH/EN.
//   EN (PWM) = do lon, PH (DIR) = chieu. EN = 0 -> phanh (2 low-side dong).
//   nSLEEP chung cho ca 4 driver: 0 = ngu (ra ngoai Hi-Z, dong co tha troi).
#pragma once
#include <Arduino.h>

class Drv8874 {
 public:
  void begin(uint8_t pwm_pin, uint8_t dir_pin, uint8_t ledc_channel, bool invert);
  // duty trong [-1, 1]; dau = chieu.
  void set(float duty);

 private:
  uint8_t pwm_ = 0, dir_ = 0, ch_ = 0;
  bool inv_ = false;
  uint32_t max_ = (1u << 10) - 1;
};
