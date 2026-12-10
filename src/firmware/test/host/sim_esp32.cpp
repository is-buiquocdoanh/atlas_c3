// sim_esp32.cpp - Gia lap ESP32 tren PC Linux de thu PC-side (tools/base_cli.py, ROS 2 hardware
// interface) khi chua co mach. Tao cong serial ao (pty), dung CHINH BaseController + giao thuc cua
// firmware, va mo hinh dong co bac 1. Dung: ./sim_esp32 [duong_dan_symlink]
//   vi du: ./sim_esp32 /tmp/ttyMECANUM   roi dat port:=/tmp/ttyMECANUM trong ROS.
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include "base_controller.h"
#include "mecanum_protocol.h"

int main(int argc, char** argv) {
  int fd = posix_openpt(O_RDWR | O_NOCTTY);
  if (fd < 0 || grantpt(fd) || unlockpt(fd)) { perror("pty"); return 1; }
  std::string slave = ptsname(fd);
  termios tio{}; tcgetattr(fd, &tio); cfmakeraw(&tio); tcsetattr(fd, TCSANOW, &tio);
  fcntl(fd, F_SETFL, O_NONBLOCK);
  if (argc > 1) { unlink(argv[1]); if (symlink(slave.c_str(), argv[1]) == 0) slave = argv[1]; }
  std::printf("ESP32 gia lap tai: %s\n", slave.c_str());
  std::fflush(stdout);

  BaseController bc; BaseConfig cfg; PidGains g;
  int32_t counts[4] = {0, 0, 0, 0};
  double pos[4] = {0, 0, 0, 0}, w[4] = {0, 0, 0, 0}, yaw = 0;
  bc.init(cfg, g, counts, 0);
  mproto::Parser rx;
  const double dt = 0.005, VBAT = 19.0, WNL = 13.6;
  const double R = 0.034, K = 0.149 + 0.122;  // ban kinh banh, lx + ly
  // 4 dong co khong giong nhau (sai so che tao): he so toc do, hang so thoi gian, ma sat tinh
  const double GAIN[4] = {1.00, 0.90, 1.08, 0.95};
  const double TAUW[4] = {0.05, 0.065, 0.045, 0.055};
  const double DEADBAND = 0.04;  // duty < 4 % khong thang duoc ma sat
  auto send = [&](uint8_t type, const void* p, uint8_t len) {
    uint8_t buf[128]; uint32_t n = mproto::encode(type, p, len, buf, sizeof(buf));
    if (write(fd, buf, n) < 0) { /* PC chua mo cong: bo qua */ }
  };
  auto t0 = std::chrono::steady_clock::now();
  uint32_t cycle = 0;
  bool reset_req = false;
  for (;;) {
    t0 += std::chrono::microseconds(5000);
    std::this_thread::sleep_until(t0);
    uint32_t t_us = cycle * 5000u, t_ms = cycle * 5u;
    ++cycle;
    uint8_t b[512]; ssize_t n;
    while ((n = read(fd, b, sizeof(b))) > 0) {
      for (ssize_t i = 0; i < n; ++i) if (rx.feed(b[i])) {
        switch (rx.type()) {
          case mproto::CMD_WHEEL_VEL: { mproto::CmdWheelVel c; if (rx.get(c)) bc.setTarget(c.w, t_ms); break; }
          case mproto::CMD_ENABLE: { mproto::CmdEnable c; if (rx.get(c)) { bc.setEnabled(c.enable); std::printf("enable=%d\n", c.enable); std::fflush(stdout);} break; }
          case mproto::CMD_SET_PID: { mproto::CmdSetPid c; if (rx.get(c)) { PidGains gg; gg.kp=c.kp; gg.ki=c.ki; gg.kd=c.kd; gg.kff=c.kff; gg.max_duty=c.max_duty; bc.setGains(gg); std::printf("pid kp=%.3f ki=%.3f kff=%.3f max=%.2f\n", c.kp, c.ki, c.kff, c.max_duty); std::fflush(stdout);} break; }
          case mproto::CMD_RESET_ENC: reset_req = true; break;
          case mproto::CMD_PING: { mproto::CmdPing c; if (rx.get(c)) { mproto::InfoMsg m{c.token, mproto::PROTOCOL_VERSION, 0, cfg.counts_per_rev}; send(mproto::MSG_INFO, &m, sizeof(m)); } break; }
          default: break;
        }
      }
    }
    if (reset_req) { for (int i = 0; i < 4; ++i) { pos[i] = 0; counts[i] = 0; } bc.rebase(counts, t_us); reset_req = false; }
    for (int i = 0; i < 4; ++i) counts[i] = (int32_t)std::floor(pos[i] / (2 * M_PI) * cfg.counts_per_rev);
    float duty[4];
    bc.step(counts, t_us, t_ms, (float)dt, duty);
    for (int i = 0; i < 4; ++i) {
      double d = duty[i];
      d = (std::fabs(d) < DEADBAND) ? 0.0 : d - std::copysign(DEADBAND, d);
      w[i] += (d * VBAT / 12.0 * WNL * GAIN[i] - w[i]) / TAUW[i] * dt;
      pos[i] += w[i] * dt;
    }
    if (cycle % 2 == 0) {
      mproto::StateMsg s; bc.fillState(s, true, t_ms); send(mproto::MSG_STATE, &s, sizeof(s));
      // IMU gia: wz tu dong hoc thuan mecanum
      double wz = R / (4 * K) * (-w[0] + w[1] - w[2] + w[3]);
      yaw += wz * 0.01;
      mproto::ImuMsg im{};
      im.t_us = t_us;
      im.q[0] = (float)std::cos(yaw / 2); im.q[3] = (float)std::sin(yaw / 2);
      im.gyro[2] = (float)wz; im.acc[2] = 9.80665f; im.rpy[2] = (float)yaw;
      send(mproto::MSG_IMU, &im, sizeof(im));
    }
  }
}
