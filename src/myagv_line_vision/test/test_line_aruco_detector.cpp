#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include "myagv_line_vision/line_aruco_detector.hpp"

using namespace myagv_line_vision;

namespace
{

cv::Mat render_aruco_marker(int id, int side_px)
{
  cv::Mat marker;
#if MYAGV_OPENCV_NEW_ARUCO_API
  auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  cv::aruco::generateImageMarker(dict, id, side_px, marker, 1);
#else
  auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  cv::aruco::drawMarker(dict, id, side_px, marker, 1);
#endif
  cv::Mat bgr;
  cv::cvtColor(marker, bgr, cv::COLOR_GRAY2BGR);
  return bgr;
}

}  // namespace

TEST(LineArucoDetectorTest, DetectsCenteredAndShiftedDarkLine)
{
  VisionConfig cfg;
  cfg.line_mode = LineMode::DARK_GRAYSCALE;
  cfg.critical_error_x_threshold = 0.70;
  cfg.critical_deviation_frames = 3;
  LineArucoDetector det(cfg);

  // Lantai semen terang (210) + garis hitam pekat (20) di tengah x=160
  cv::Mat frame(240, 320, CV_8UC3, cv::Scalar(210, 210, 210));
  cv::rectangle(frame, cv::Rect(148, 0, 24, 240), cv::Scalar(20, 20, 20), cv::FILLED);

  auto res = det.process(frame);
  EXPECT_TRUE(res.line_detected);
  EXPECT_NEAR(res.error_x, 0.0f, 0.05f);
  EXPECT_FALSE(res.critical_deviation);

  // Garis melenceng jauh ke kanan (x ~ 285 -> error_x > 0.70) selama 3 frame berturut-turut
  cv::Mat shifted(240, 320, CV_8UC3, cv::Scalar(210, 210, 210));
  cv::rectangle(shifted, cv::Rect(272, 0, 22, 240), cv::Scalar(20, 20, 20), cv::FILLED);

  EXPECT_FALSE(det.process(shifted).critical_deviation);
  EXPECT_FALSE(det.process(shifted).critical_deviation);
  auto r3 = det.process(shifted);
  EXPECT_TRUE(r3.line_detected);
  EXPECT_GT(r3.error_x, 0.70f);
  EXPECT_TRUE(r3.critical_deviation);
}

TEST(LineArucoDetectorTest, DetectsYellowLineInHsvMode)
{
  VisionConfig cfg;
  cfg.line_mode = LineMode::HSV_SINGLE_COLOR;
  LineArucoDetector det(cfg);

  // Lantai gelap (50) + garis kuning cerah BGR(0, 220, 240) di sisi kiri (x ~ 88)
  cv::Mat frame(240, 320, CV_8UC3, cv::Scalar(50, 50, 50));
  cv::rectangle(frame, cv::Rect(76, 0, 24, 240), cv::Scalar(0, 220, 240), cv::FILLED);

  auto res = det.process(frame);
  EXPECT_TRUE(res.line_detected);
  EXPECT_LT(res.error_x, -0.35f);
}

TEST(LineArucoDetectorTest, DetectsArucoAndMasksItFromDarkLine)
{
  VisionConfig cfg;
  cfg.line_mode = LineMode::DARK_GRAYSCALE;
  cfg.aruco_debounce_frames = 2;
  cfg.mask_aruco_from_line = true;
  LineArucoDetector det(cfg);

  // Lantai terang + garis hitam di tengah + stiker ArUco ID 2 (Tray 2) di sisi kanan dengan quiet zone putih
  cv::Mat frame(240, 320, CV_8UC3, cv::Scalar(205, 205, 205));
  cv::rectangle(frame, cv::Rect(150, 0, 20, 240), cv::Scalar(18, 18, 18), cv::FILLED);

  // Quiet zone putih (255) + marker 60x60 px ID 2 di kanan
  cv::rectangle(frame, cv::Rect(205, 90, 84, 84), cv::Scalar(255, 255, 255), cv::FILLED);
  cv::Mat marker = render_aruco_marker(2, 60);
  marker.copyTo(frame(cv::Rect(217, 102, 60, 60)));

  // Frame 1: belum lolos debounce (butuh 2 frame)
  auto r1 = det.process(frame);
  EXPECT_EQ(r1.raw_aruco_id, 2);
  EXPECT_EQ(r1.aruco_id, -1);

  // Frame 2: lolos debounce -> ID 2 (PLOT_STOP), dan centroid garis tetap di tengah (tidak ketarik ArUco!)
  auto r2 = det.process(frame);
  EXPECT_EQ(r2.aruco_id, 2);
  EXPECT_EQ(r2.marker_type, MarkerType::PLOT_STOP);
  EXPECT_GT(r2.aruco_size_px, 50.0f);
  EXPECT_NEAR(r2.aruco_yaw_deg, 0.0f, 5.0f);
  EXPECT_TRUE(r2.line_detected);
  EXPECT_NEAR(r2.error_x, 0.0f, 0.08f);
}
