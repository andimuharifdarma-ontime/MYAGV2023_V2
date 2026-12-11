#ifndef MYAGV_LINE_VISION__LINE_ARUCO_DETECTOR_HPP_
#define MYAGV_LINE_VISION__LINE_ARUCO_DETECTOR_HPP_

#include <opencv2/core.hpp>

#if (CV_VERSION_MAJOR > 4) || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
#include <opencv2/objdetect/aruco_detector.hpp>
#define MYAGV_OPENCV_NEW_ARUCO_API 1
#else
#include <opencv2/aruco.hpp>
#define MYAGV_OPENCV_NEW_ARUCO_API 0
#endif

#include <string>
#include <vector>

#include "myagv_line_vision/vision_logic.hpp"

namespace myagv_line_vision
{

struct DetectionResult
{
  // Garis jalur utama
  float error_x = 0.0f;
  float line_angle_error = 0.0f;
  bool line_detected = false;
  bool critical_deviation = false;
  int line_area_px = 0;
  cv::Point2f line_centroid_full{-1.0f, -1.0f};

  // ArUco Marker (DICT_4X4_50) setelah debouncing konsekutif
  int raw_aruco_id = -1;
  int aruco_id = -1;
  MarkerType marker_type = MarkerType::NONE;
  float aruco_center_x = 0.0f;
  float aruco_center_y = 0.0f;
  float aruco_yaw_deg = 0.0f;
  float aruco_size_px = 0.0f;
  std::vector<cv::Point2f> selected_corners;
};

class LineArucoDetector
{
public:
  explicit LineArucoDetector(const VisionConfig & config = VisionConfig{});

  void set_config(const VisionConfig & config);
  const VisionConfig & config() const { return config_; }
  void reset_debouncers();

  /// Proses 1 frame BGR (default 320x240) tanpa alokasi berlebih.
  DetectionResult process(const cv::Mat & bgr_frame);

  /// Gambar overlay diagnostik (hanya dipakai saat kalibrasi/debug, tidak di production headless).
  void draw_debug_overlay(cv::Mat & bgr_canvas, const DetectionResult & res) const;

  /// Akses read-only binary mask garis terakhir untuk tampilan debug side-by-side.
  const cv::Mat & last_line_mask() const { return mask_buf_; }

private:
  cv::Rect compute_line_roi(const cv::Size & frame_size) const;

  VisionConfig config_;
  ArucoDebouncer aruco_debouncer_;
  BoolDebouncer critical_debouncer_;

#if MYAGV_OPENCV_NEW_ARUCO_API
  cv::aruco::Dictionary aruco_dict_;
  cv::aruco::DetectorParameters aruco_params_;
  cv::aruco::ArucoDetector aruco_detector_;
#else
  cv::Ptr<cv::aruco::Dictionary> aruco_dict_;
  cv::Ptr<cv::aruco::DetectorParameters> aruco_params_;
#endif

  // Reusable scratch buffers to keep Raspberry Pi 4 CPU & allocations minimal
  cv::Mat gray_buf_;
  cv::Mat blur_buf_;
  cv::Mat mask_buf_;
  cv::Mat contour_mask_buf_;
  cv::Mat dark_cap_buf_;
  cv::Mat hsv_buf_;
  cv::Mat morph_kernel_;
};

}  // namespace myagv_line_vision

#endif  // MYAGV_LINE_VISION__LINE_ARUCO_DETECTOR_HPP_

