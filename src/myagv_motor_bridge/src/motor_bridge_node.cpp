#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "myagv_interfaces/msg/estop_cmd.hpp"
#include "myagv_motor_bridge/protocol_6byte.hpp"
#include "rclcpp/rclcpp.hpp"

namespace myagv_motor_bridge
{

class MotorBridgeNode : public rclcpp::Node
{
public:
  MotorBridgeNode()
  : Node("motor_bridge_node")
  {
    // Hard Constraint #4: Pertahankan /dev/ttyAMA2 protokol 6-byte (115200 baud)
    serial_port_ = this->declare_parameter<std::string>("serial_port", "/dev/ttyAMA2");
    baudrate_ = this->declare_parameter<int>("baudrate", 115200);
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    estop_topic_ = this->declare_parameter<std::string>("estop_topic", "/agv/estop_cmd");
    watchdog_timeout_ms_ = this->declare_parameter<int>("watchdog_timeout_ms", 500);
    tx_rate_hz_ = this->declare_parameter<int>("tx_rate_hz", 20);
    dry_run_ = this->declare_parameter<bool>("dry_run", false);

    limits_.vx_max = this->declare_parameter<double>("vx_max", 0.20);
    limits_.vy_max = this->declare_parameter<double>("vy_max", 0.20);
    limits_.wz_max = this->declare_parameter<double>("wz_max", 0.80);
    limits_.linear_scale = this->declare_parameter<double>("linear_scale", 100.0);
    limits_.angular_scale = this->declare_parameter<double>("angular_scale", 100.0);
    limits_.invert_vx = this->declare_parameter<bool>("invert_vx", false);
    limits_.invert_vy = this->declare_parameter<bool>("invert_vy", false);
    limits_.invert_wz = this->declare_parameter<bool>("invert_wz", false);

    guard_.set_timeout(static_cast<double>(watchdog_timeout_ms_) / 1000.0);

    if (!dry_run_) {
      if (!open_serial()) {
        RCLCPP_WARN(
          this->get_logger(),
          "Serial port '%s' not available yet; will retry safely while keeping STOP state.",
          serial_port_.c_str());
      } else {
        // Pastikan motor langsung menerima STOP saat startup
        send_stop_burst(2);
      }
    } else {
      RCLCPP_WARN(this->get_logger(), "Running motor_bridge_node in DRY_RUN mode (no serial TX).");
    }

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_,
      rclcpp::QoS(10),
      std::bind(&MotorBridgeNode::on_cmd_vel, this, std::placeholders::_1));

    estop_sub_ = this->create_subscription<myagv_interfaces::msg::EstopCmd>(
      estop_topic_,
      rclcpp::QoS(10).reliable(),
      std::bind(&MotorBridgeNode::on_estop, this, std::placeholders::_1));

    const int period_ms = std::max(20, 1000 / std::max(1, tx_rate_hz_));
    tx_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(period_ms),
      std::bind(&MotorBridgeNode::on_tx_timer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "motor_bridge_node started | port=%s@%d | watchdog=%dms | vx_max=%.2f vy_max=%.2f wz_max=%.2f | dry_run=%s",
      serial_port_.c_str(), baudrate_, watchdog_timeout_ms_,
      limits_.vx_max, limits_.vy_max, limits_.wz_max, dry_run_ ? "true" : "false");
  }

  ~MotorBridgeNode() override
  {
    emergency_shutdown_stop();
  }

  void emergency_shutdown_stop()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    shutting_down_ = true;
    guard_.trigger_estop();
    if (!dry_run_ && serial_fd_ >= 0) {
      send_stop_burst_locked(3);
      ::close(serial_fd_);
      serial_fd_ = -1;
    }
  }

private:
  static double steady_now_sec()
  {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration<double>(now).count();
  }

  static speed_t baud_to_termios(int baud)
  {
    switch (baud) {
      case 57600: return B57600;
      case 115200: return B115200;
      case 230400: return B230400;
      default: return B115200;
    }
  }

  bool open_serial()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return open_serial_locked();
  }

  bool open_serial_locked()
  {
    if (serial_fd_ >= 0) {
      ::close(serial_fd_);
      serial_fd_ = -1;
    }
    const int fd = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Failed to open %s: %s", serial_port_.c_str(), std::strerror(errno));
      return false;
    }

    struct termios tty;
    std::memset(&tty, 0, sizeof(tty));
    if (::tcgetattr(fd, &tty) != 0) {
      RCLCPP_ERROR(this->get_logger(), "tcgetattr failed on %s: %s", serial_port_.c_str(), std::strerror(errno));
      ::close(fd);
      return false;
    }

    ::cfmakeraw(&tty);
    const speed_t spd = baud_to_termios(baudrate_);
    ::cfsetispeed(&tty, spd);
    ::cfsetospeed(&tty, spd);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;

    if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(this->get_logger(), "tcsetattr failed on %s: %s", serial_port_.c_str(), std::strerror(errno));
      ::close(fd);
      return false;
    }

    ::tcflush(fd, TCIOFLUSH);
    serial_fd_ = fd;
    RCLCPP_INFO(this->get_logger(), "Opened Motor MCU serial port %s @ %d baud (8N1).", serial_port_.c_str(), baudrate_);
    return true;
  }

  bool write_packet_locked(const std::array<uint8_t, 6> & pkt)
  {
    if (dry_run_) {
      return true;
    }
    if (serial_fd_ < 0) {
      if (!open_serial_locked()) {
        return false;
      }
    }
    const ssize_t n = ::write(serial_fd_, pkt.data(), pkt.size());
    if (n != static_cast<ssize_t>(pkt.size())) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Serial write failed (%zd/6 bytes, errno=%d); reopening %s", n, errno, serial_port_.c_str());
      ::close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }
    return true;
  }

  void send_stop_burst(int count)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    send_stop_burst_locked(count);
  }

  void send_stop_burst_locked(int count)
  {
    const auto stop_pkt = make_stop_packet();
    for (int i = 0; i < count; ++i) {
      write_packet_locked(stop_pkt);
      if (i + 1 < count) {
        ::usleep(10000);
      }
    }
  }

  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    TwistCommand cmd{msg->linear.x, msg->linear.y, msg->angular.z};
    guard_.update_cmd(cmd, steady_now_sec());
    if (watchdog_warned_ && !guard_.is_estop_latched()) {
      watchdog_warned_ = false;
      RCLCPP_INFO(this->get_logger(), "Watchdog cleared: receiving /cmd_vel.");
    }
  }

  void on_estop(const myagv_interfaces::msg::EstopCmd::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (msg->action == "STOP") {
      guard_.trigger_estop();
      // Kirim STOP segera (tidak menunggu timer berikutnya -> latensi E-Stop minimal!)
      send_stop_burst_locked(2);
      RCLCPP_WARN(this->get_logger(), "HARDWARE E-STOP LATCHED (reason=%s).", msg->reason.c_str());
    } else if (msg->action == "RESET") {
      guard_.reset_estop();
      send_stop_burst_locked(1);
      RCLCPP_INFO(this->get_logger(), "Hardware E-Stop latch RESET (motors remain stopped until new /cmd_vel).");
    }
  }

  void on_tx_timer()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutting_down_) {
      return;
    }
    const double now = steady_now_sec();
    const bool expired = guard_.is_watchdog_expired(now);
    const TwistCommand eff = guard_.effective_command(now);

    if (expired && !watchdog_warned_ && !guard_.is_estop_latched()) {
      watchdog_warned_ = true;
      RCLCPP_WARN(
        this->get_logger(),
        "Watchdog timeout (>%d ms without /cmd_vel) -> sending STOP (0, 0, 0).",
        watchdog_timeout_ms_);
    }

    const auto pkt = encode_6byte_packet(eff, limits_);
    write_packet_locked(pkt);
  }

  std::string serial_port_;
  std::string cmd_vel_topic_;
  std::string estop_topic_;
  int baudrate_ = 115200;
  int watchdog_timeout_ms_ = 500;
  int tx_rate_hz_ = 20;
  bool dry_run_ = false;

  VelocityLimits limits_;
  MotorSafetyGuard guard_;
  bool watchdog_warned_ = false;

  std::mutex mutex_;
  int serial_fd_ = -1;
  bool shutting_down_ = false;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<myagv_interfaces::msg::EstopCmd>::SharedPtr estop_sub_;
  rclcpp::TimerBase::SharedPtr tx_timer_;
};

}  // namespace myagv_motor_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<myagv_motor_bridge::MotorBridgeNode>();
  rclcpp::on_shutdown([node]() { node->emergency_shutdown_stop(); });
  rclcpp::spin(node);
  node->emergency_shutdown_stop();
  rclcpp::shutdown();
  return 0;
}
