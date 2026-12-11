#include "myagv_line_vision/vision_logic.hpp"

#include <cmath>
#include <iostream>

#if defined(__has_include) && __has_include(<gtest/gtest.h>)
#include <gtest/gtest.h>
#define MYAGV_HAS_GTEST 1
#else
#define MYAGV_HAS_GTEST 0
#endif

using namespace myagv_line_vision;

#if MYAGV_HAS_GTEST

TEST(VisionLogicTest, ClassifyArucoIds)
{
  IdMappingConfig cfg;
  EXPECT_EQ(classify_aruco_id(0, cfg), MarkerType::HOME_BASE);
  EXPECT_EQ(classify_aruco_id(1, cfg), MarkerType::PLOT_STOP);
  EXPECT_EQ(classify_aruco_id(2, cfg), MarkerType::PLOT_STOP);
  EXPECT_EQ(classify_aruco_id(4, cfg), MarkerType::PLOT_STOP);
  EXPECT_EQ(classify_aruco_id(5, cfg), MarkerType::NONE);
  EXPECT_EQ(classify_aruco_id(10, cfg), MarkerType::INTERSECTION);
  EXPECT_EQ(classify_aruco_id(14, cfg), MarkerType::INTERSECTION);
  EXPECT_EQ(classify_aruco_id(18, cfg), MarkerType::INTERSECTION);
  EXPECT_EQ(classify_aruco_id(49, cfg), MarkerType::HARD_STOP);
  EXPECT_EQ(classify_aruco_id(-1, cfg), MarkerType::NONE);
  EXPECT_EQ(classify_aruco_id(50, cfg), MarkerType::NONE);
}

TEST(VisionLogicTest, ArucoDebouncerConsecutive)
{
  ArucoDebouncer deb(3);
  EXPECT_EQ(deb.update(2), -1);
  EXPECT_EQ(deb.update(2), -1);
  EXPECT_EQ(deb.update(2), 2);
  EXPECT_EQ(deb.update(2), 2);
  // Single-frame glitch resets streak
  EXPECT_EQ(deb.update(14), -1);
  EXPECT_EQ(deb.update(2), -1);
  EXPECT_EQ(deb.update(-1), -1);
}

TEST(VisionLogicTest, CriticalDeviationDebouncer)
{
  BoolDebouncer deb(3);
  EXPECT_FALSE(deb.update(true));
  EXPECT_FALSE(deb.update(true));
  EXPECT_TRUE(deb.update(true));
  EXPECT_FALSE(deb.update(false));
  EXPECT_FALSE(deb.update(true));
}

TEST(VisionLogicTest, NormalizeErrorXAndYaw)
{
  EXPECT_NEAR(normalize_error_x(160.0, 320.0), 0.0, 1e-6);
  EXPECT_NEAR(normalize_error_x(0.0, 320.0), -1.0, 1e-6);
  EXPECT_NEAR(normalize_error_x(320.0, 320.0), 1.0, 1e-6);
  EXPECT_NEAR(normalize_error_x(400.0, 320.0), 1.0, 1e-6);
  EXPECT_NEAR(compute_marker_yaw_deg(10.0, 0.0), 0.0, 1e-6);
  EXPECT_NEAR(compute_marker_yaw_deg(0.0, 10.0), 90.0, 1e-6);
  EXPECT_NEAR(compute_marker_yaw_deg(0.0, -10.0), -90.0, 1e-6);
}

TEST(VisionLogicTest, RejectHardcodedNumericCameraIndex)
{
  EXPECT_FALSE(is_valid_camera_device_path(""));
  EXPECT_FALSE(is_valid_camera_device_path("0"));
  EXPECT_FALSE(is_valid_camera_device_path("1"));
  EXPECT_FALSE(is_valid_camera_device_path("12"));
  EXPECT_TRUE(is_valid_camera_device_path("/dev/video_line_cam"));
  EXPECT_TRUE(is_valid_camera_device_path("/dev/v4l/by-id/usb-Logitech_C270-video-index0"));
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
  // 1. Classify ArUco IDs
  IdMappingConfig cfg;
  CHECK(classify_aruco_id(0, cfg) == MarkerType::HOME_BASE);
  CHECK(classify_aruco_id(1, cfg) == MarkerType::PLOT_STOP);
  CHECK(classify_aruco_id(2, cfg) == MarkerType::PLOT_STOP);
  CHECK(classify_aruco_id(4, cfg) == MarkerType::PLOT_STOP);
  CHECK(classify_aruco_id(5, cfg) == MarkerType::NONE);
  CHECK(classify_aruco_id(10, cfg) == MarkerType::INTERSECTION);
  CHECK(classify_aruco_id(14, cfg) == MarkerType::INTERSECTION);
  CHECK(classify_aruco_id(18, cfg) == MarkerType::INTERSECTION);
  CHECK(classify_aruco_id(49, cfg) == MarkerType::HARD_STOP);
  CHECK(classify_aruco_id(-1, cfg) == MarkerType::NONE);
  CHECK(classify_aruco_id(50, cfg) == MarkerType::NONE);
  CHECK(marker_type_to_string(MarkerType::PLOT_STOP) == "PLOT_STOP");

  // 2. ArUco debouncer
  ArucoDebouncer adeb(3);
  CHECK(adeb.update(2) == -1);
  CHECK(adeb.update(2) == -1);
  CHECK(adeb.update(2) == 2);
  CHECK(adeb.update(2) == 2);
  CHECK(adeb.update(14) == -1);
  CHECK(adeb.update(2) == -1);
  CHECK(adeb.update(-1) == -1);

  // 3. Critical deviation debouncer
  BoolDebouncer bdeb(3);
  CHECK(!bdeb.update(true));
  CHECK(!bdeb.update(true));
  CHECK(bdeb.update(true));
  CHECK(!bdeb.update(false));
  CHECK(!bdeb.update(true));

  // 4. Error normalization & yaw angle
  CHECK(std::fabs(normalize_error_x(160.0, 320.0) - 0.0) < 1e-6);
  CHECK(std::fabs(normalize_error_x(0.0, 320.0) - (-1.0)) < 1e-6);
  CHECK(std::fabs(normalize_error_x(320.0, 320.0) - 1.0) < 1e-6);
  CHECK(std::fabs(normalize_error_x(500.0, 320.0) - 1.0) < 1e-6);
  CHECK(std::fabs(compute_marker_yaw_deg(10.0, 0.0) - 0.0) < 1e-6);
  CHECK(std::fabs(compute_marker_yaw_deg(0.0, 10.0) - 90.0) < 1e-6);
  CHECK(std::fabs(compute_marker_yaw_deg(0.0, -10.0) - (-90.0)) < 1e-6);

  // 5. Hard Constraint #3: reject numeric camera indices
  CHECK(!is_valid_camera_device_path(""));
  CHECK(!is_valid_camera_device_path("0"));
  CHECK(!is_valid_camera_device_path("1"));
  CHECK(!is_valid_camera_device_path("12"));
  CHECK(is_valid_camera_device_path("/dev/video_line_cam"));
  CHECK(is_valid_camera_device_path("/dev/v4l/by-id/usb-Cam-video-index0"));

  // 6. Line mode parsing
  CHECK(parse_line_mode("DARK_GRAYSCALE") == LineMode::DARK_GRAYSCALE);
  CHECK(parse_line_mode("HSV_SINGLE_COLOR") == LineMode::HSV_SINGLE_COLOR);

  std::cout << "PASS: All 6 vision_logic C++17 test groups succeeded!" << std::endl;
  return 0;
}
#endif
