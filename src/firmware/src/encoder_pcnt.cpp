#include "encoder_pcnt.h"

bool PcntEncoder::begin(pcnt_unit_t unit, int pin_a, int pin_b, uint16_t filter) {
  unit_ = unit;
  // Chan 34-39 khong co pull-up noi; lenh pullup bi bo qua tren cac chan do (can tro ngoai).
  pinMode(pin_a, INPUT);
  pinMode(pin_b, INPUT);

  // Kenh 0: dem canh cua A, chieu do B quyet dinh
  pcnt_config_t c0 = {};
  c0.pulse_gpio_num = pin_a;
  c0.ctrl_gpio_num = pin_b;
  c0.channel = PCNT_CHANNEL_0;
  c0.unit = unit;
  c0.pos_mode = PCNT_COUNT_DEC;
  c0.neg_mode = PCNT_COUNT_INC;
  c0.lctrl_mode = PCNT_MODE_REVERSE;
  c0.hctrl_mode = PCNT_MODE_KEEP;
  c0.counter_h_lim = LIMIT;
  c0.counter_l_lim = -LIMIT;
  if (pcnt_unit_config(&c0) != ESP_OK) return false;

  // Kenh 1: dem canh cua B, chieu do A quyet dinh -> tong cong x4
  pcnt_config_t c1 = c0;
  c1.pulse_gpio_num = pin_b;
  c1.ctrl_gpio_num = pin_a;
  c1.channel = PCNT_CHANNEL_1;
  c1.pos_mode = PCNT_COUNT_DEC;
  c1.neg_mode = PCNT_COUNT_INC;
  c1.lctrl_mode = PCNT_MODE_KEEP;
  c1.hctrl_mode = PCNT_MODE_REVERSE;
  if (pcnt_unit_config(&c1) != ESP_OK) return false;

  if (filter > 1023) filter = 1023;
  pcnt_set_filter_value(unit_, filter);
  pcnt_filter_enable(unit_);
  pcnt_counter_pause(unit_);
  pcnt_counter_clear(unit_);
  pcnt_counter_resume(unit_);
  last_ = 0;
  total_ = 0;
  return true;
}

int32_t PcntEncoder::update() {
  int16_t now = 0;
  pcnt_get_counter_value(unit_, &now);
  int32_t d = (int32_t)now - (int32_t)last_;
  if (d > LIMIT / 2) d -= LIMIT;        // vua cham -LIMIT va ve 0 (dang dem lui)
  else if (d < -LIMIT / 2) d += LIMIT;  // vua cham +LIMIT va ve 0 (dang dem tien)
  last_ = now;
  total_ += d;
  return total_;
}

void PcntEncoder::clear() {
  pcnt_counter_clear(unit_);
  last_ = 0;
  total_ = 0;
}
