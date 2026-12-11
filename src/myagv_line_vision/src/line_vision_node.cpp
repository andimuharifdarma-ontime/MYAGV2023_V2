#include <chrono>
#include <cstdio>
#include <memory>
#include <string>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "myagv_interfaces/msg/line_vision.hpp"
#include "myagv_line_vision/line_aruco_detector.hpp"
#include "rclcpp/rclcpp.hpp"

namespace myagv_line_vision
{

class LineVisionNode : public rclcpp::Node
{
public:
  LineVisionNode()
  : Node("line_vision_node")
  {
    // Parameter kamera USB (WAJIB path permanen, DILARANG hardcode indeks "0" — Hard Constraint #3)
    camera_device_path_ = this->declare_parameter<std::string>("camera_device_path", "/dev/video_line_cam");
    frame_width_ = this->declare_parameter<int>("frame_width", 320);
    frame_height_ = this->declare_parameter<int>("frame_height", 240);
    target_fps_ = this->declare_parameter<int>("target_fps", 20);
    use_mjpg_ = this->declare_parameter<bool>("use_mjpg", true);
    publish_topic_ = this->declare_parameter<std::string>("publish_topic", "/agv/line_vision");
    debug_snapshot_path_ = this->declare_parameter<std::string>("debug_snapshot_path", "");
    debug_snapshot_interval_ms_ = this->declare_parameter<int>("debug_snapshot_interval_ms", 250);

    if (!is_valid_camera_device_path(camera_device_path_)) {
      RCLCPP_FATAL(
        this->get_logger(),
        "INVALID camera_device_path='%s'. Hardcoding integer indices like '0' is forbidden "
        "(conflicts with CSI ov5647/libcamera). Use '/dev/v4l/by-id/...' or '/dev/video_line_cam'.",
        camera_device_path_.c_str());
      throw std::invalid_argument("Invalid camera_device_path");
    }

    VisionConfig cfg;
    cfg.line_mode = parse_line_mode(this->declare_parameter<std::string>("line_mode", "DARK_GRAYSCALE"));
    cfg.line_roi_y_start = this->declare_parameter<double>("line_roi_y_start", 0.45);
    cfg.line_roi_y_end = this->declare_parameter<double>("line_roi_y_end", 0.95);
    cfg.line_roi_x_start = this->declare_parameter<double>("line_roi_x_start", 0.05);
    cfg.line_roi_x_end = this->declare_parameter<double>("line_roi_x_end", 0.95);

    cfg.adaptive_block_size = this->declare_parameter<int>("adaptive_block_size", 101);
    cfg.adaptive_c = this->declare_parameter<double>("adaptive_c", 15.0);
    cfg.dark_max_gray = this->declare_parameter<int>("dark_max_gray", 135);

    cfg.hsv_h_min = this->declare_parameter<int>("hsv_h_min", 18);
    cfg.hsv_h_max = this->declare_parameter<int>("hsv_h_max", 38);
    cfg.hsv_s_min = this->declare_parameter<int>("hsv_s_min", 90);
    cfg.hsv_s_max = this->declare_parameter<int>("hsv_s_max", 255);
    cfg.hsv_v_min = this->declare_parameter<int>("hsv_v_min", 90);
    cfg.hsv_v_max = this->declare_parameter<int>("hsv_v_max", 255);

    cfg.morph_kernel_size = this->declare_parameter<int>("morph_kernel_size", 5);
    cfg.min_line_area_px = this->declare_parameter<int>("min_line_area_px", 250);
    cfg.max_line_width_ratio = this->declare_parameter<double>("max_line_width_ratio", 0.55);

    cfg.critical_error_x_threshold = this->declare_parameter<double>("critical_error_x_threshold", 0.70);
    cfg.critical_deviation_frames = this->declare_parameter<int>("critical_deviation_frames", 3);

    cfg.mask_aruco_from_line = this->declare_parameter<bool>("mask_aruco_from_line", true);
    cfg.aruco_mask_padding_ratio = this->declare_parameter<double>("aruco_mask_padding_ratio", 0.25);
    cfg.min_aruco_size_px = this->declare_parameter<double>("min_aruco_size_px", 24.0);
    cfg.aruco_debounce_frames = this->declare_parameter<int>("aruco_debounce_frames", 2);

    cfg.id_mapping.home_id = this->declare_parameter<int>("id_mapping.home_id", 0);
    cfg.id_mapping.plot_id_min = this->declare_parameter<int>("id_mapping.plot_id_min", 1);
    cfg.id_mapping.plot_id_max = this->declare_parameter<int>("id_mapping.plot_id_max", 4);
    cfg.id_mapping.intersection_id_min = this->declare_parameter<int>("id_mapping.intersection_id_min", 10);
    cfg.id_mapping.intersection_id_max = this->declare_parameter<int>("id_mapping.intersection_id_max", 18);
    cfg.id_mapping.hard_stop_id = this->declare_parameter<int>("id_mapping.hard_stop_id", 49);

    detector_.set_config(cfg);

    pub_ = this->create_publisher<myagv_interfaces::msg::LineVision>(publish_topic_, rclcpp::SensorDataQoS());

    open_camera();
    last_frame_time_ = std::chrono::steady_clock::now();
    last_snapshot_time_ = last_frame_time_;

    const auto period_ms = std::max(20, 1000 / std::max(1, target_fps_));
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(period_ms),
      std::bind(&LineVisionNode::on_timer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "line_vision_node started | device=%s | %dx%d@%dFPS | mode=%s | topic=%s",
      camera_device_path_.c_str(), frame_width_, frame_height_, target_fps_,
      cfg.line_mode == LineMode::DARK_GRAYSCALE ? "DARK_GRAYSCALE" : "HSV_SINGLE_COLOR",
      publish_topic_.c_str());
  }

  ~LineVisionNode() override
  {
    if (cap_.isOpened()) {
      cap_.release();
    }
  }

private:
  bool open_camera()
  {
    if (cap_.isOpened()) {
      cap_.release();
    }
    cap_.open(camera_device_path_, cv::CAP_V4L2);
    if (!cap_.isOpened()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Cannot open USB Webcam at '%s'. Will retry...", camera_device_path_.c_str());
      return false;
    }
    if (use_mjpg_) {
      cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    }
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, frame_width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, frame_height_);
    cap_.set(cv::CAP_PROP_FPS, target_fps_);
    cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
    const int actual_w = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
    const int actual_h = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
    const double actual_fps = cap_.get(cv::CAP_PROP_FPS);
    RCLCPP_INFO(
      this->get_logger(),
      "Opened USB Webcam '%s' (negotiated %dx%d @ %.1f FPS -> processing %dx%d).",
      camera_device_path_.c_str(), actual_w, actual_h, actual_fps, frame_width_, frame_height_);
    return true;
  }

  void publish_failsafe_empty()
  {
    myagv_interfaces::msg::LineVision msg;
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = "line_cam_link";
    msg.error_x = 0.0f;
    msg.line_angle_error = 0.0f;
    msg.line_detected = false;
    msg.critical_deviation = false;
    msg.line_area_px = 0;
    msg.aruco_id = -1;
    msg.marker_type = "NONE";
    msg.vision_fps = 0.0f;
    pub_->publish(msg);
  }

  void on_timer()
  {
    if (!cap_.isOpened()) {
      detector_.reset_debouncers();
      publish_failsafe_empty();
      open_camera();
      return;
    }

    if (!cap_.read(frame_buf_) || frame_buf_.empty()) {
      ++consecutive_read_failures_;
      publish_failsafe_empty();
      if (consecutive_read_failures_ >= 10) {
        RCLCPP_WARN(this->get_logger(), "USB Webcam read failed 10x; reopening '%s'.", camera_device_path_.c_str());
        consecutive_read_failures_ = 0;
        detector_.reset_debouncers();
        open_camera();
      }
      return;
    }
    consecutive_read_failures_ = 0;

    // Pastikan dimensi frame konsisten dengan frame_width_ x frame_height_ jika kamera mengabaikan set resolusi
    const cv::Mat * proc_frame = &frame_buf_;
    if (frame_buf_.cols != frame_width_ || frame_buf_.rows != frame_height_) {
      cv::resize(frame_buf_, resized_buf_, cv::Size(frame_width_, frame_height_), 0.0, 0.0, cv::INTER_AREA);
      proc_frame = &resized_buf_;
    }

    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - last_frame_time_).count();
    last_frame_time_ = now;
    if (dt > 1e-4) {
      const double inst_fps = 1.0 / dt;
      ema_fps_ = (ema_fps_ <= 0.0) ? inst_fps : (0.85 * ema_fps_ + 0.15 * inst_fps);
    }

    const DetectionResult res = detector_.process(*proc_frame);

    myagv_interfaces::msg::LineVision msg;
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = "line_cam_link";
    msg.error_x = res.error_x;
    msg.line_angle_error = res.line_angle_error;
    msg.line_detected = res.line_detected;
    msg.critical_deviation = res.critical_deviation;
    msg.line_area_px = res.line_area_px;
    msg.aruco_id = res.aruco_id;
    msg.marker_type = marker_type_to_string(res.marker_type);
    msg.aruco_center_x = res.aruco_center_x;
    msg.aruco_center_y = res.aruco_center_y;
    msg.aruco_yaw_deg = res.aruco_yaw_deg;
    msg.aruco_size_px = res.aruco_size_px;
    msg.vision_fps = static_cast<float>(ema_fps_);
    pub_->publish(msg);

    if (!debug_snapshot_path_.empty()) {
      const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_snapshot_time_).count();
      if (elapsed_ms >= debug_snapshot_interval_ms_) {
        last_snapshot_time_ = now;
        write_debug_snapshot(*proc_frame, res);
      }
    }
  }

  void write_debug_snapshot(const cv::Mat & proc_frame, const DetectionResult & res)
  {
    cv::Mat left = proc_frame.clone();
    detector_.draw_debug_overlay(left, res);

    // Side-by-side: kiri = preview kamera + overlay, kanan = binary mask ROI garis hitam
    cv::Mat right(left.size(), CV_8UC3, cv::Scalar(30, 30, 30));
    const cv::Mat & mask = detector_.last_line_mask();
    if (!mask.empty()) {
      cv::Mat mask_bgr;
      cv::cvtColor(mask, mask_bgr, cv::COLOR_GRAY2BGR);
      const int y0 = std::max(0, (right.rows - mask_bgr.rows) / 2);
      const int x0 = std::max(0, (right.cols - mask_bgr.cols) / 2);
      const int w = std::min(mask_bgr.cols, right.cols - x0);
      const int h = std::min(mask_bgr.rows, right.rows - y0);
      if (w > 0 && h > 0) {
        mask_bgr(cv::Rect(0, 0, w, h)).copyTo(right(cv::Rect(x0, y0, w, h)));
      }
    }
    cv::putText(right, "LINE BINARY MASK", cv::Point(8, 16), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 255), 1);

    cv::Mat combined;
    cv::hconcat(left, right, combined);
    const std::string tmp_path = debug_snapshot_path_ + ".tmp.jpg";
    if (cv::imwrite(tmp_path, combined, {cv::IMWRITE_JPEG_QUALITY, 80})) {
      std::rename(tmp_path.c_str(), debug_snapshot_path_.c_str());
    }
  }

  std::string camera_device_path_;
  std::string publish_topic_;
  std::string debug_snapshot_path_;
  int debug_snapshot_interval_ms_ = 250;
  int frame_width_ = 320;
  int frame_height_ = 240;
  int target_fps_ = 20;
  bool use_mjpg_ = true;

  cv::VideoCapture cap_;
  cv::Mat frame_buf_;
  cv::Mat resized_buf_;
  LineArucoDetector detector_;
  rclcpp::Publisher<myagv_interfaces::msg::LineVision>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  int consecutive_read_failures_ = 0;
  std::chrono::steady_clock::time_point last_frame_time_;
  std::chrono::steady_clock::time_point last_snapshot_time_;
  double ema_fps_ = 0.0;
};

}  // namespace myagv_line_vision

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<myagv_line_vision::LineVisionNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("line_vision_node"), "Fatal error: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
