// wt901.h - Bo tach goi tin WitMotion WT901C (ban TTL/UART, giao thuc chuan 0x55).
// Khong phu thuoc Arduino -> test duoc tren PC.
//
// Moi goi 11 byte: 0x55 | TYPE | 8 byte du lieu (4 x int16 LE) | SUM (tong 10 byte dau, lay 8 bit thap)
//   0x51 gia toc   : ax, ay, az (/32768 * 16 g), nhiet do
//   0x52 van toc goc: wx, wy, wz (/32768 * 2000 deg/s), dien ap
//   0x53 goc Euler : roll, pitch, yaw (/32768 * 180 deg), version
//   0x59 quaternion: q0(w), q1, q2, q3 (/32768)
// Mac dinh xuat xuong: 9600 baud, 10 Hz, chi co 0x51 0x52 0x53 (co the them 0x54 tu truong).
// Lenh CMD_IMU_SETUP trong firmware doi sang 115200 baud, 100 Hz, them 0x59.
// (Theo tai lieu WitMotion "WIT standard protocol"; kiem tra lai bang phan mem WitMotion neu khac.)
#pragma once
#include <math.h>
#include <stdint.h>

class Wt901Parser {
 public:
  struct Data {
    float acc[3] = {0, 0, 0};   // m/s^2
    float gyro[3] = {0, 0, 0};  // rad/s
    float rpy[3] = {0, 0, 0};   // rad
    float q[4] = {1, 0, 0, 0};  // w x y z
    bool has_quat = false;      // da tung nhan goi 0x59
  };

  // Tra ve true khi vua nhan xong 1 "bo" du lieu moi. Mot bo ket thuc o goi 0x59
  // neu IMU co gui quaternion, nguoc lai o goi 0x53 (goc Euler).
  bool feed(uint8_t b) {
    if (idx_ == 0 && b != 0x55) return false;
    buf_[idx_++] = b;
    if (idx_ < 11) return false;
    idx_ = 0;
    uint8_t sum = 0;
    for (int i = 0; i < 10; ++i) sum += buf_[i];
    if (sum != buf_[10]) {
      ++errors_;
      // Thu dong bo lai: tim 0x55 tiep theo trong 10 byte da nhan
      for (int i = 1; i < 11; ++i) {
        if (buf_[i] == 0x55) {
          int n = 11 - i;
          for (int k = 0; k < n; ++k) buf_[k] = buf_[i + k];
          idx_ = n;
          break;
        }
      }
      return false;
    }
    ++frames_;
    int16_t v[4];
    for (int i = 0; i < 4; ++i) v[i] = (int16_t)((uint16_t)buf_[2 + 2 * i] | ((uint16_t)buf_[3 + 2 * i] << 8));
    const float G = 9.80665f, DEG = 3.14159265f / 180.f;
    switch (buf_[1]) {
      case 0x51: for (int i = 0; i < 3; ++i) d_.acc[i] = v[i] / 32768.f * 16.f * G; break;
      case 0x52: for (int i = 0; i < 3; ++i) d_.gyro[i] = v[i] / 32768.f * 2000.f * DEG; break;
      case 0x53:
        for (int i = 0; i < 3; ++i) d_.rpy[i] = v[i] / 32768.f * 180.f * DEG;
        if (!d_.has_quat) { eulerToQuat(); return true; }
        break;
      case 0x59: {
        float n = 0;
        for (int i = 0; i < 4; ++i) { d_.q[i] = v[i] / 32768.f; n += d_.q[i] * d_.q[i]; }
        n = sqrtf(n);
        if (n > 1e-3f) for (int i = 0; i < 4; ++i) d_.q[i] /= n;
        d_.has_quat = true;
        return true;
      }
      default: break;
    }
    return false;
  }
  const Data& data() const { return d_; }
  uint32_t errors() const { return errors_; }
  uint32_t frames() const { return frames_; }

 private:
  void eulerToQuat() {  // ZYX (yaw-pitch-roll)
    float cr = cosf(d_.rpy[0] * .5f), sr = sinf(d_.rpy[0] * .5f);
    float cp = cosf(d_.rpy[1] * .5f), sp = sinf(d_.rpy[1] * .5f);
    float cy = cosf(d_.rpy[2] * .5f), sy = sinf(d_.rpy[2] * .5f);
    d_.q[0] = cr * cp * cy + sr * sp * sy;
    d_.q[1] = sr * cp * cy - cr * sp * sy;
    d_.q[2] = cr * sp * cy + sr * cp * sy;
    d_.q[3] = cr * cp * sy - sr * sp * cy;
  }
  uint8_t buf_[11];
  int idx_ = 0;
  Data d_;
  uint32_t errors_ = 0, frames_ = 0;
};

// Cac lenh cau hinh WT901C (giao thuc WIT): FF AA <reg> <dataL> <dataH>
namespace wt901cmd {
static const uint8_t UNLOCK[5]   = {0xFF, 0xAA, 0x69, 0x88, 0xB5};
static const uint8_t RATE_100[5] = {0xFF, 0xAA, 0x03, 0x09, 0x00};  // RRATE: 0x09 = 100 Hz
// RSW (noi dung xuat): ACC(bit1) | GYRO(bit2) | ANGLE(bit3) | QUATER(bit9) = 0x020E
static const uint8_t CONTENT[5]  = {0xFF, 0xAA, 0x02, 0x0E, 0x02};
static const uint8_t BAUD_115200[5] = {0xFF, 0xAA, 0x04, 0x06, 0x00};  // BAUD: 0x06 = 115200
static const uint8_t SAVE[5]     = {0xFF, 0xAA, 0x00, 0x00, 0x00};
}  // namespace wt901cmd
