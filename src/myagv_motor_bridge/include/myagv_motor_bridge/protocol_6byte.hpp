#ifndef MYAGV_MOTOR_BRIDGE__PROTOCOL_6BYTE_HPP_
#define MYAGV_MOTOR_BRIDGE__PROTOCOL_6BYTE_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace myagv_motor_bridge
{

constexpr uint8_t kHeaderByte0 = 0xFE;
constexpr uint8_t kHeaderByte1 = 0xFE;
constexpr uint8_t kZeroByte = 128;  // 0x80 -> kecepatan 0.0

struct VelocityLimits
{
  double vx_max = 0.20;      // m/s (PRD Bagian 7: batas aman lorong sempit <= 0.20 m/s)
  double vy_max = 0.20;      // m/s (strafing Mecanum)
  double wz_max = 0.80;      // rad/s (spin in-place 90 deg)
  double linear_scale = 100.0;   // 1 m/s -> 100 unit byte
  double angular_scale = 100.0;  // 1 rad/s -> 100 unit byte
  bool invert_vx = false;
  bool invert_vy = false;
  bool invert_wz = false;
};

struct TwistCommand
{
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
};

inline double clamp_symmetric(double value, double max_abs)
{
  if (!std::isfinite(value)) {
    return 0.0;
  }
  const double lim = std::max(0.0, max_abs);
  return std::max(-lim, std::min(lim, value));
}

inline uint8_t velocity_to_byte(double value, double max_abs, double scale, bool invert)
{
  double clamped = clamp_symmetric(value, max_abs);
  if (invert) {
    clamped = -clamped;
  }
  const int raw = static_cast<int>(std::lround(clamped * scale)) + static_cast<int>(kZeroByte);
  const int bounded = std::max(0, std::min(255, raw));
  return static_cast<uint8_t>(bounded);
}

/// Encode perintah (vx, vy, wz) menjadi paket serial 6-byte resmi Elephant Robotics myAGV 2023:
/// [0xFE, 0xFE, vx_byte, vy_byte, wz_byte, (vx_byte + vy_byte + wz_byte) & 0xFF]
inline std::array<uint8_t, 6> encode_6byte_packet(const TwistCommand & cmd, const VelocityLimits & lim)
{
  const uint8_t vx_b = velocity_to_byte(cmd.vx, lim.vx_max, lim.linear_scale, lim.invert_vx);
  const uint8_t vy_b = velocity_to_byte(cmd.vy, lim.vy_max, lim.linear_scale, lim.invert_vy);
  const uint8_t wz_b = velocity_to_byte(cmd.wz, lim.wz_max, lim.angular_scale, lim.invert_wz);
  const uint8_t checksum = static_cast<uint8_t>((vx_b + vy_b + wz_b) & 0xFF);
  return {kHeaderByte0, kHeaderByte1, vx_b, vy_b, wz_b, checksum};
}

/// Paket STOP penuh (vx=0, vy=0, wz=0) -> {0xFE, 0xFE, 128, 128, 128, 128}
inline constexpr std::array<uint8_t, 6> make_stop_packet()
{
  return {kHeaderByte0, kHeaderByte1, kZeroByte, kZeroByte, kZeroByte, kZeroByte};
}

/// Logika watchdog 500 ms + latch E-Stop independen untuk unit test deterministik.
class MotorSafetyGuard
{
public:
  explicit MotorSafetyGuard(double watchdog_timeout_sec = 0.5)
  : watchdog_timeout_sec_(std::max(0.05, watchdog_timeout_sec))
  {
  }

  void set_timeout(double timeout_sec)
  {
    watchdog_timeout_sec_ = std::max(0.05, timeout_sec);
  }

  void update_cmd(const TwistCommand & cmd, double now_sec)
  {
    last_cmd_ = cmd;
    last_cmd_time_sec_ = now_sec;
    has_cmd_ = true;
  }

  void trigger_estop() { estop_latched_ = true; }
  void reset_estop()
  {
    estop_latched_ = false;
    last_cmd_ = TwistCommand{};
    has_cmd_ = false;
  }

  bool is_estop_latched() const { return estop_latched_; }

  bool is_watchdog_expired(double now_sec) const
  {
    if (!has_cmd_) {
      return true;
    }
    return (now_sec - last_cmd_time_sec_) > watchdog_timeout_sec_;
  }

  TwistCommand effective_command(double now_sec) const
  {
    if (estop_latched_ || is_watchdog_expired(now_sec)) {
      return TwistCommand{0.0, 0.0, 0.0};
    }
    return last_cmd_;
  }

private:
  double watchdog_timeout_sec_;
  TwistCommand last_cmd_{};
  double last_cmd_time_sec_ = 0.0;
  bool has_cmd_ = false;
  bool estop_latched_ = false;
};

}  // namespace myagv_motor_bridge

#endif  // MYAGV_MOTOR_BRIDGE__PROTOCOL_6BYTE_HPP_
