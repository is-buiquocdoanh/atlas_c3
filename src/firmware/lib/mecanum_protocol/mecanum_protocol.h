// mecanum_protocol.h
// Giao thuc serial giua PC (ROS 2 hardware interface) va ESP32.
// FILE NAY DUOC DUNG CHUNG: firmware/lib/mecanum_protocol/ va
// atlas_c3/src/c3_hardware/include/c3_hardware/mecanum_protocol.h
// Sua o mot cho thi copy sang cho kia (tools/check_protocol_sync.sh kiem tra).
//
// Khung (frame):
//   0xAA 0x55 | type (u8) | len (u8) | payload[len] | crc16 (u16, little endian)
//   crc16 = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) tinh tren type, len, payload.
//   Moi so nhieu byte deu little endian (ESP32 va x86 deu la little endian).
//
// Thu tu banh trong moi mang [4]: 0 = FL (truoc trai), 1 = FR (truoc phai),
//                                2 = RL (sau trai),   3 = RR (sau phai).
// Chieu duong cua banh: banh lan lam robot di TIEN (+x).
#pragma once
#include <stdint.h>
#include <string.h>

namespace mproto {

static const uint8_t SYNC1 = 0xAA;
static const uint8_t SYNC2 = 0x55;
static const uint8_t MAX_PAYLOAD = 96;
static const uint32_t PROTOCOL_VERSION = 1;

enum MsgType : uint8_t {
  // PC -> ESP32
  CMD_WHEEL_VEL = 0x01,  // CmdWheelVel: van toc goc dat cho 4 banh [rad/s]
  CMD_ENABLE    = 0x02,  // CmdEnable: 1 = bat driver (nSLEEP = 1), 0 = tat
  CMD_SET_PID   = 0x03,  // CmdSetPid: doi he so PID luc chay
  CMD_RESET_ENC = 0x04,  // (khong payload) dua bo dem encoder ve 0
  CMD_IMU_SETUP = 0x05,  // (khong payload) cau hinh WT901C: 115200, 100 Hz, co quaternion
  CMD_PING      = 0x06,  // CmdPing
  // ESP32 -> PC
  MSG_STATE     = 0x81,  // StateMsg, gui deu dan (mac dinh 100 Hz)
  MSG_IMU       = 0x82,  // ImuMsg, gui khi co du lieu IMU moi
  MSG_INFO      = 0x83,  // InfoMsg, tra loi PING va gui 1 lan luc khoi dong
};

// Co trang thai trong StateMsg.flags
enum StateFlags : uint8_t {
  FLAG_ENABLED   = 1 << 0,  // driver dang bat
  FLAG_WATCHDOG  = 1 << 1,  // qua lau khong nhan lenh van toc -> dang ep ve 0
  FLAG_IMU_OK    = 1 << 2,  // IMU co du lieu trong 200 ms gan nhat
  FLAG_SATURATED = 1 << 3,  // it nhat 1 banh dang o max_duty
  FLAG_STALL     = 1 << 4,  // it nhat 1 banh bi ket (duty max ma khong quay)
};

#pragma pack(push, 1)
struct CmdWheelVel { float w[4]; };                     // 16 B
struct CmdEnable   { uint8_t enable; };                 // 1 B
struct CmdSetPid   { float kp, ki, kd, kff, max_duty; };// 20 B
struct CmdPing     { uint32_t token; };                 // 4 B

struct StateMsg {
  uint32_t t_us;      // micros() cua ESP32 luc lay mau
  int32_t  enc[4];    // so xung encoder tich luy (x4), da dao chieu theo config
  float    vel[4];    // van toc goc banh do duoc [rad/s] (da loc)
  float    duty[4];   // duty dang xuat -1..1
  uint8_t  flags;     // StateFlags
  uint8_t  seq;       // tang 1 moi goi, de PC phat hien mat goi
  uint16_t cmd_age_ms;// thoi gian tu lenh van toc cuoi cung (bao hoa 65535)
};                    // 56 B

struct ImuMsg {
  uint32_t t_us;
  float q[4];         // quaternion w, x, y, z
  float gyro[3];      // rad/s
  float acc[3];       // m/s^2
  float rpy[3];       // rad (roll, pitch, yaw) tu WT901C
};                    // 56 B

struct InfoMsg {
  uint32_t token;           // lap lai token cua PING (0 khi khoi dong)
  uint32_t protocol_version;
  uint32_t fw_build;        // so build firmware
  float counts_per_rev;     // xung / vong banh (x4)
};                          // 16 B
#pragma pack(pop)

static_assert(sizeof(StateMsg) == 56, "StateMsg size");
static_assert(sizeof(ImuMsg) == 56, "ImuMsg size");

inline uint16_t crc16_update(uint16_t crc, uint8_t b) {
  crc ^= (uint16_t)b << 8;
  for (int i = 0; i < 8; ++i) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  return crc;
}

inline uint16_t crc16(const uint8_t* d, uint32_t n, uint16_t crc = 0xFFFF) {
  for (uint32_t i = 0; i < n; ++i) crc = crc16_update(crc, d[i]);
  return crc;
}

// Dong goi 1 frame vao buf. Tra ve so byte (0 neu loi). buf can >= len + 6.
inline uint32_t encode(uint8_t type, const void* payload, uint8_t len, uint8_t* buf, uint32_t buf_size) {
  if (len > MAX_PAYLOAD || buf_size < (uint32_t)len + 6) return 0;
  buf[0] = SYNC1; buf[1] = SYNC2; buf[2] = type; buf[3] = len;
  if (len) memcpy(buf + 4, payload, len);
  uint16_t c = crc16(buf + 2, (uint32_t)len + 2);
  buf[4 + len] = (uint8_t)(c & 0xFF);
  buf[5 + len] = (uint8_t)(c >> 8);
  return (uint32_t)len + 6;
}

// Bo tach frame theo tung byte (state machine). Dung giong nhau tren ESP32 va PC.
class Parser {
 public:
  // Tra ve true khi vua nhan du 1 frame hop le; doc type(), len(), payload().
  bool feed(uint8_t b) {
    switch (st_) {
      case 0: if (b == SYNC1) st_ = 1; break;
      case 1: st_ = (b == SYNC2) ? 2 : (b == SYNC1 ? 1 : 0); break;
      case 2: type_ = b; st_ = 3; break;
      case 3:
        len_ = b; idx_ = 0;
        if (len_ > MAX_PAYLOAD) { ++errors_; st_ = 0; }
        else st_ = len_ ? 4 : 5;
        break;
      case 4: buf_[idx_++] = b; if (idx_ >= len_) st_ = 5; break;
      case 5: crc_lo_ = b; st_ = 6; break;
      case 6: {
        st_ = 0;
        uint16_t rx = (uint16_t)crc_lo_ | ((uint16_t)b << 8);
        uint8_t hdr[2] = {type_, len_};
        uint16_t c = crc16(buf_, len_, crc16(hdr, 2));
        if (c == rx) { ++frames_; return true; }
        ++errors_;
        break;
      }
    }
    return false;
  }
  uint8_t type() const { return type_; }
  uint8_t len() const { return len_; }
  const uint8_t* payload() const { return buf_; }
  template <typename T> bool get(T& out) const {
    if (len_ != sizeof(T)) return false;
    memcpy(&out, buf_, sizeof(T));
    return true;
  }
  uint32_t errors() const { return errors_; }
  uint32_t frames() const { return frames_; }

 private:
  uint8_t st_ = 0, type_ = 0, len_ = 0, idx_ = 0, crc_lo_ = 0;
  uint8_t buf_[MAX_PAYLOAD];
  uint32_t errors_ = 0, frames_ = 0;
};

}  // namespace mproto
