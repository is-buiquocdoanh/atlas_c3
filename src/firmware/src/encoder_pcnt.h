// encoder_pcnt.h - Doc encoder quadrature x4 bang bo dem phan cung PCNT cua ESP32.
// Bo dem phan cung dem moi canh A/B (x4), khong ton CPU, khong mat xung khi CPU ban.
//
// Mo rong 16 -> 32 bit KHONG dung ngat: PCNT tu ve 0 khi cham +-LIMIT. Ta goi update()
// deu dan (moi chu ky dieu khien 5 ms, toi da ~25 xung/chu ky << LIMIT/2) va tinh hieu so
// co xu ly vong (modulo LIMIT). Cach nay khong co race condition giua ngat va lan doc.
#pragma once
#include <Arduino.h>
#include <driver/pcnt.h>

class PcntEncoder {
 public:
  // unit: 0..7 (ESP32 co 8 unit). filter: so chu ky APB (80 MHz) loai xung nhieu ngan hon, toi da 1023.
  bool begin(pcnt_unit_t unit, int pin_a, int pin_b, uint16_t filter = 250);
  // Goi deu dan (>= 1 lan / 100 ms o toc do toi da). Tra ve so xung tich luy 32 bit.
  int32_t update();
  int32_t total() const { return total_; }
  void clear();

 private:
  pcnt_unit_t unit_ = PCNT_UNIT_0;
  int16_t last_ = 0;
  int32_t total_ = 0;
  static const int16_t LIMIT = 30000;
};
