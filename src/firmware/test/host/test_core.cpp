// Unit test tren PC cho cac phan khong phu thuoc phan cung.
#include <cmath>
#include <cstdio>
#include <vector>

#include "base_controller.h"
#include "mecanum_protocol.h"
#include "wheel_pid.h"
#include "wt901.h"

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++g_fail; } } while (0)

static void test_crc() {
  const char* s = "123456789";
  CHECK(mproto::crc16((const uint8_t*)s, 9) == 0x29B1);  // CRC-16/CCITT-FALSE check value
}

static void test_roundtrip() {
  mproto::CmdWheelVel c{{1.5f, -2.f, 3.25f, 0.f}};
  uint8_t buf[128];
  uint32_t n = mproto::encode(mproto::CMD_WHEEL_VEL, &c, sizeof(c), buf, sizeof(buf));
  CHECK(n == 22);
  mproto::Parser p;
  // rac phia truoc + 1 frame hong + frame dung
  std::vector<uint8_t> stream = {0x00, 0xAA, 0x13, 0xAA};
  std::vector<uint8_t> bad(buf, buf + n); bad[6] ^= 1;
  stream.insert(stream.end(), bad.begin(), bad.end());
  stream.insert(stream.end(), buf, buf + n);
  int got = 0;
  for (uint8_t b : stream) if (p.feed(b)) {
    ++got;
    mproto::CmdWheelVel r;
    CHECK(p.type() == mproto::CMD_WHEEL_VEL);
    CHECK(p.get(r));
    CHECK(r.w[0] == 1.5f && r.w[1] == -2.f && r.w[2] == 3.25f);
  }
  CHECK(got == 1);
  CHECK(p.errors() == 1);
}

static void test_wt901() {
  Wt901Parser w;
  auto frame = [](uint8_t type, int16_t a, int16_t b, int16_t c, int16_t d) {
    std::vector<uint8_t> f = {0x55, type};
    for (int16_t v : {a, b, c, d}) { f.push_back(v & 0xFF); f.push_back((uint16_t)v >> 8); }
    uint8_t s = 0; for (int i = 0; i < 10; ++i) s += f[i];
    f.push_back(s);
    return f;
  };
  std::vector<uint8_t> st = {0x12, 0x55};  // rac
  auto add = [&](std::vector<uint8_t> f) { st.insert(st.end(), f.begin(), f.end()); };
  add(frame(0x51, 0, 0, 2048, 0));        // az = 1 g
  add(frame(0x52, 0, 0, 1638, 0));        // wz ~ 100 deg/s
  add(frame(0x53, 0, 0, 16384, 0));       // yaw = 90 deg
  int sets = 0;
  for (uint8_t b : st) if (w.feed(b)) ++sets;
  CHECK(sets == 1);
  auto& d = w.data();
  CHECK(std::fabs(d.acc[2] - 9.80665f) < 0.01f);
  CHECK(std::fabs(d.gyro[2] - 100.f * M_PI / 180.f) < 0.01f);
  CHECK(std::fabs(d.rpy[2] - M_PI / 2) < 1e-3f);
  CHECK(std::fabs(d.q[0] - std::cos(M_PI / 4)) < 1e-3f && std::fabs(d.q[3] - std::sin(M_PI / 4)) < 1e-3f);
  // quaternion goi 0x59 -> uu tien quaternion
  st.clear(); add(frame(0x59, 32767, 0, 0, 0));
  sets = 0; for (uint8_t b : st) if (w.feed(b)) ++sets;
  CHECK(sets == 1 && d.has_quat && std::fabs(d.q[0] - 1.f) < 1e-4f);
}

// Mo phong 1 banh: w' = (duty * Vbat / 12 * W_NL - w) / tau
static void test_controller_tracks() {
  BaseController bc;
  BaseConfig cfg;
  PidGains g;
  int32_t counts[4] = {0, 0, 0, 0};
  double pos[4] = {0, 0, 0, 0}, w[4] = {0, 0, 0, 0};
  uint32_t t_us = 0, t_ms = 0;
  bc.init(cfg, g, counts, t_us);
  bc.setEnabled(true);
  const float tgt[4] = {5.f, -5.f, 10.f, 0.f};
  float duty[4];
  const double dt = 0.005, VBAT = 19.0, WNL = 13.6, TAU = 0.05;
  for (int k = 0; k < 600; ++k) {  // 3 s
    if (k % 10 == 0) bc.setTarget(tgt, t_ms);
    t_us += 5000; t_ms += 5;
    for (int i = 0; i < 4; ++i) counts[i] = (int32_t)std::floor(pos[i] / (2 * M_PI) * cfg.counts_per_rev);
    bc.step(counts, t_us, t_ms, (float)dt, duty);
    for (int i = 0; i < 4; ++i) {
      double wss = duty[i] * VBAT / 12.0 * WNL;
      w[i] += (wss - w[i]) / TAU * dt;
      pos[i] += w[i] * dt;
    }
  }
  for (int i = 0; i < 4; ++i) {
    std::printf("  banh %d: dat %.2f  thuc %.2f  do %.2f  duty %.3f\n", i, tgt[i], w[i], bc.velocity()[i], duty[i]);
    CHECK(std::fabs(w[i] - tgt[i]) < 0.3);
  }
  // Watchdog: ngung gui lenh -> ve 0
  for (int k = 0; k < 300; ++k) {
    t_us += 5000; t_ms += 5;
    for (int i = 0; i < 4; ++i) counts[i] = (int32_t)std::floor(pos[i] / (2 * M_PI) * cfg.counts_per_rev);
    bc.step(counts, t_us, t_ms, (float)dt, duty);
    for (int i = 0; i < 4; ++i) { w[i] += (duty[i] * VBAT / 12.0 * WNL - w[i]) / TAU * dt; pos[i] += w[i] * dt; }
  }
  mproto::StateMsg s; bc.fillState(s, false, t_ms);
  CHECK(s.flags & mproto::FLAG_WATCHDOG);
  for (int i = 0; i < 4; ++i) CHECK(std::fabs(w[i]) < 0.3 && duty[i] == 0.f);
}

static void test_stall_flag() {
  BaseController bc; BaseConfig cfg; PidGains g;
  int32_t counts[4] = {0, 0, 0, 0};
  bc.init(cfg, g, counts, 0);
  bc.setEnabled(true);
  const float tgt[4] = {8.f, 8.f, 8.f, 8.f};
  float duty[4];
  uint32_t t_ms = 0;
  for (int k = 0; k < 400; ++k) {  // banh bi giu chat 2 s
    t_ms += 5;
    bc.setTarget(tgt, t_ms);
    bc.step(counts, t_ms * 1000, t_ms, 0.005f, duty);
  }
  mproto::StateMsg s; bc.fillState(s, true, t_ms);
  CHECK(s.flags & mproto::FLAG_STALL);
  CHECK(s.flags & mproto::FLAG_SATURATED);
  CHECK(std::fabs(duty[0] - g.max_duty) < 1e-6f);
}

int main() {
  test_crc();
  test_roundtrip();
  test_wt901();
  test_controller_tracks();
  test_stall_flag();
  std::printf(g_fail ? "%d TEST LOI\n" : "TAT CA TEST DAT\n", g_fail);
  return g_fail ? 1 : 0;
}
