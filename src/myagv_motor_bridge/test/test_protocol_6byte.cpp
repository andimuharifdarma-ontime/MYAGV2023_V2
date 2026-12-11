#include "myagv_motor_bridge/protocol_6byte.hpp"

#include <cmath>
#include <iostream>
#include <limits>

#if defined(__has_include) && __has_include(<gtest/gtest.h>)
#include <gtest/gtest.h>
#define MYAGV_HAS_GTEST 1
#else
#define MYAGV_HAS_GTEST 0
#endif

using namespace myagv_motor_bridge;

#if MYAGV_HAS_GTEST

TEST(Protocol6ByteTest, StopPacketExactBytes)
{
  const auto stop = make_stop_packet();
  EXPECT_EQ(stop[0], 0xFE);
  EXPECT_EQ(stop[1], 0xFE);
  EXPECT_EQ(stop[2], 128);
  EXPECT_EQ(stop[3], 128);
  EXPECT_EQ(stop[4], 128);
  EXPECT_EQ(stop[5], 128);  // (128+128+128) & 0xFF == 128

  VelocityLimits lim;
  const auto enc = encode_6byte_packet(TwistCommand{0.0, 0.0, 0.0}, lim);
  EXPECT_EQ(enc, stop);
}

TEST(Protocol6ByteTest, ForwardStrafeRotateAndClamping)
{
  VelocityLimits lim;
  lim.vx_max = 0.20;
  lim.vy_max = 0.20;
  lim.wz_max = 0.80;

  // Maju 0.15 m/s, strafe kiri -0.10 m/s, putar +0.50 rad/s
  const auto p = encode_6byte_packet(TwistCommand{0.15, -0.10, 0.50}, lim);
  EXPECT_EQ(p[0], 0xFE);
  EXPECT_EQ(p[1], 0xFE);
  EXPECT_EQ(p[2], 143);  // 128 + 15
  EXPECT_EQ(p[3], 118);  // 128 - 10
  EXPECT_EQ(p[4], 178);  // 128 + 50
  EXPECT_EQ(p[5], static_cast<uint8_t>((143 + 118 + 178) & 0xFF));

  // Clamping: perintah 1.5 m/s wajib dipotong ke vx_max 0.20 m/s (148)
  const auto clamped = encode_6byte_packet(TwistCommand{1.5, -2.0, 5.0}, lim);
  EXPECT_EQ(clamped[2], 148);
  EXPECT_EQ(clamped[3], 108);
  EXPECT_EQ(clamped[4], 208);

  // NaN / Inf wajib aman menjadi 0 (128)
  const auto nan_pkt = encode_6byte_packet(
    TwistCommand{std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), 0.0}, lim);
  EXPECT_EQ(nan_pkt, make_stop_packet());
}

TEST(Protocol6ByteTest, Watchdog500msAndEstopLatch)
{
  MotorSafetyGuard guard(0.5);
  // Awal: belum ada cmd -> STOP
  auto c0 = guard.effective_command(1.0);
  EXPECT_DOUBLE_EQ(c0.vx, 0.0);

  // Terima cmd di t=1.0 -> aktif di t=1.45, expired di t=1.55
  guard.update_cmd(TwistCommand{0.15, 0.0, 0.0}, 1.0);
  EXPECT_DOUBLE_EQ(guard.effective_command(1.45).vx, 0.15);
  EXPECT_DOUBLE_EQ(guard.effective_command(1.55).vx, 0.0);

  // E-Stop latch mengunci roda walau cmd baru datang sampai RESET
  guard.update_cmd(TwistCommand{0.15, 0.0, 0.0}, 2.0);
  guard.trigger_estop();
  guard.update_cmd(TwistCommand{0.15, 0.0, 0.0}, 2.1);
  EXPECT_DOUBLE_EQ(guard.effective_command(2.15).vx, 0.0);

  // Setelah RESET, tetap diam sampai ada cmd baru
  guard.reset_estop();
  EXPECT_DOUBLE_EQ(guard.effective_command(2.2).vx, 0.0);
  guard.update_cmd(TwistCommand{0.12, 0.0, 0.0}, 2.3);
  EXPECT_DOUBLE_EQ(guard.effective_command(2.35).vx, 0.12);
}

#else

#define CHECK(cond)                                                              \
  do {                                                                           \
    if (!(cond)) {                                                               \
      std::cerr << "FAIL at line " << __LINE__ << ": " << #cond << std::endl;    \
      return 1;                                                                  \
    }                                                                            \
  } while (0)

int main()
{
  const auto stop = make_stop_packet();
  CHECK(stop[0] == 0xFE && stop[1] == 0xFE && stop[2] == 128 && stop[3] == 128 && stop[4] == 128 && stop[5] == 128);

  VelocityLimits lim;
  CHECK(encode_6byte_packet(TwistCommand{0.0, 0.0, 0.0}, lim) == stop);

  const auto p = encode_6byte_packet(TwistCommand{0.15, -0.10, 0.50}, lim);
  CHECK(p[2] == 143 && p[3] == 118 && p[4] == 178);
  CHECK(p[5] == static_cast<uint8_t>((143 + 118 + 178) & 0xFF));

  const auto clamped = encode_6byte_packet(TwistCommand{1.5, -2.0, 5.0}, lim);
  CHECK(clamped[2] == 148 && clamped[3] == 108 && clamped[4] == 208);

  const auto nan_pkt = encode_6byte_packet(
    TwistCommand{std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), 0.0}, lim);
  CHECK(nan_pkt == stop);

  MotorSafetyGuard guard(0.5);
  CHECK(guard.effective_command(1.0).vx == 0.0);
  guard.update_cmd(TwistCommand{0.15, 0.0, 0.0}, 1.0);
  CHECK(std::fabs(guard.effective_command(1.45).vx - 0.15) < 1e-9);
  CHECK(guard.effective_command(1.55).vx == 0.0);
  guard.update_cmd(TwistCommand{0.15, 0.0, 0.0}, 2.0);
  guard.trigger_estop();
  guard.update_cmd(TwistCommand{0.15, 0.0, 0.0}, 2.1);
  CHECK(guard.effective_command(2.15).vx == 0.0);
  guard.reset_estop();
  CHECK(guard.effective_command(2.2).vx == 0.0);
  guard.update_cmd(TwistCommand{0.12, 0.0, 0.0}, 2.3);
  CHECK(std::fabs(guard.effective_command(2.35).vx - 0.12) < 1e-9);

  std::cout << "PASS: All protocol_6byte + watchdog 500ms + E-Stop latch tests succeeded!" << std::endl;
  return 0;
}
#endif
