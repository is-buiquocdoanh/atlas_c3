#include <gtest/gtest.h>

#include "c3_hardware/mecanum_protocol.h"

TEST(Protocol, CrcCheckValue) {
  EXPECT_EQ(mproto::crc16(reinterpret_cast<const uint8_t*>("123456789"), 9), 0x29B1);
}

TEST(Protocol, RoundTripState) {
  mproto::StateMsg s{};
  s.t_us = 123456;
  s.enc[2] = -98765;
  s.vel[1] = 3.5f;
  s.flags = mproto::FLAG_ENABLED | mproto::FLAG_IMU_OK;
  uint8_t buf[128];
  uint32_t n = mproto::encode(mproto::MSG_STATE, &s, sizeof(s), buf, sizeof(buf));
  ASSERT_EQ(n, sizeof(s) + 6);
  mproto::Parser p;
  int frames = 0;
  for (uint32_t i = 0; i < n; ++i) frames += p.feed(buf[i]);
  ASSERT_EQ(frames, 1);
  mproto::StateMsg r;
  ASSERT_TRUE(p.get(r));
  EXPECT_EQ(r.t_us, 123456u);
  EXPECT_EQ(r.enc[2], -98765);
  EXPECT_FLOAT_EQ(r.vel[1], 3.5f);
  EXPECT_EQ(r.flags, s.flags);
}
