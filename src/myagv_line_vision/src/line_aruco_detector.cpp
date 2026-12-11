#include "myagv_line_vision/line_aruco_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace myagv_line_vision
{

LineArucoDetector::LineArucoDetector(const VisionConfig & config)
: config_(config),
  aruco_debouncer_(config.aruco_debounce_frames),
  critical_debouncer_(config.critical_deviation_frames)
#if MYAGV_OPENCV_NEW_ARUCO_API
  ,
  aruco_dict_(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50)),
  aruco_params_(),
  aruco_detector_(aruco_dict_, aruco_params_)
#endif
{
#if MYAGV_OPENCV_NEW_ARUCO_API
  aruco_params_.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  aruco_params_.adaptiveThreshWinSizeMin = 3;
  aruco_params_.adaptiveThreshWinSizeMax = 23;
  aruco_params_.adaptiveThreshWinSizeStep = 10;
  aruco_detector_ = cv::aruco::ArucoDetector(aruco_dict_, aruco_params_);
#else
  aruco_dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  aruco_params_ = cv::aruco::DetectorParameters::create();
  aruco_params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  aruco_params_->adaptiveThreshWinSizeMin = 3;
  aruco_params_->adaptiveThreshWinSizeMax = 23;
  aruco_params_->adaptiveThreshWinSizeStep = 10;
#endif
  set_config(config);
}

void LineArucoDetector::set_config(const VisionConfig & config)
{
  config_ = config;
  if (config_.adaptive_block_size < 3) {
    config_.adaptive_block_size = 3;
  }
  if (config_.adaptive_block_size % 2 == 0) {
    config_.adaptive_block_size += 1;
  }
  const int k = std::max(3, (config_.morph_kernel_size % 2 == 0) ? config_.morph_kernel_size + 1 : config_.morph_kernel_size);
  config_.morph_kernel_size = k;
  morph_kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
  aruco_debouncer_.set_required_frames(config_.aruco_debounce_frames);
  critical_debouncer_.set_required_frames(config_.critical_deviation_frames);
}

void LineArucoDetector::reset_debouncers()
{
  aruco_debouncer_.reset();
  critical_debouncer_.reset();
}

cv::Rect LineArucoDetector::compute_line_roi(const cv::Size & frame_size) const
{
  const int x0 = static_cast<int>(std::round(clamp_val(config_.line_roi_x_start, 0.0, 0.95) * frame_size.width));
  const int x1 = static_cast<int>(std::round(clamp_val(config_.line_roi_x_end, 0.05, 1.0) * frame_size.width));
  const int y0 = static_cast<int>(std::round(clamp_val(config_.line_roi_y_start, 0.0, 0.95) * frame_size.height));
  const int y1 = static_cast<int>(std::round(clamp_val(config_.line_roi_y_end, 0.05, 1.0) * frame_size.height));
  const int w = std::max(1, x1 - x0);
  const int h = std::max(1, y1 - y0);
  return cv::Rect(x0, y0, std::min(w, frame_size.width - x0), std::min(h, frame_size.height - y0));
}

DetectionResult LineArucoDetector::process(const cv::Mat & bgr_frame)
{
  DetectionResult res;
  if (bgr_frame.empty()) {
    res.aruco_id = aruco_debouncer_.update(-1);
    res.critical_deviation = critical_debouncer_.update(false);
    return res;
  }

  // 1. Konversi ke Grayscale (dipakai bersama oleh ArUco & mode DARK_GRAYSCALE)
  if (bgr_frame.channels() == 3) {
    cv::cvtColor(bgr_frame, gray_buf_, cv::COLOR_BGR2GRAY);
  } else if (bgr_frame.channels() == 4) {
    cv::cvtColor(bgr_frame, gray_buf_, cv::COLOR_BGRA2GRAY);
  } else {
    bgr_frame.copyTo(gray_buf_);
  }

  // 2. Deteksi ArUco DICT_4X4_50 pada full grayscale frame
  std::vector<int> marker_ids;
  std::vector<std::vector<cv::Point2f>> marker_corners;
#if MYAGV_OPENCV_NEW_ARUCO_API
  aruco_detector_.detectMarkers(gray_buf_, marker_corners, marker_ids);
#else
  cv::aruco::detectMarkers(gray_buf_, aruco_dict_, marker_corners, marker_ids, aruco_params_);
#endif

  int best_idx = -1;
  float best_score = -1.0f;
  std::vector<cv::Rect> aruco_bboxes;
  aruco_bboxes.reserve(marker_ids.size());

  for (size_t i = 0; i < marker_ids.size(); ++i) {
    const auto & corners = marker_corners[i];
    if (corners.size() != 4) {
      continue;
    }
    // Hitung ukuran rata-rata 4 sisi marker dalam piksel
    double perim = 0.0;
    for (int k = 0; k < 4; ++k) {
      perim += cv::norm(corners[k] - corners[(k + 1) % 4]);
    }
    const float avg_side = static_cast<float>(perim * 0.25);
    if (avg_side < config_.min_aruco_size_px) {
      continue;
    }

    aruco_bboxes.push_back(cv::boundingRect(corners));

    // Prioritaskan marker terdekat ke bagian bawah kamera (cy lebih besar), lalu area lebih besar
    const float cy = 0.25f * (corners[0].y + corners[1].y + corners[2].y + corners[3].y);
    const float score = cy + avg_side * 0.5f;
    if (score > best_score) {
      best_score = score;
      best_idx = static_cast<int>(i);
    }
  }

  if (best_idx >= 0) {
    const auto & c = marker_corners[static_cast<size_t>(best_idx)];
    res.raw_aruco_id = marker_ids[static_cast<size_t>(best_idx)];
    res.aruco_id = aruco_debouncer_.update(res.raw_aruco_id);
    if (res.aruco_id >= 0) {
      res.marker_type = classify_aruco_id(res.aruco_id, config_.id_mapping);
      const float cx = 0.25f * (c[0].x + c[1].x + c[2].x + c[3].x);
      const float cy = 0.25f * (c[0].y + c[1].y + c[2].y + c[3].y);
      res.aruco_center_x = static_cast<float>(normalize_error_x(cx, bgr_frame.cols));
      res.aruco_center_y = static_cast<float>(clamp_val(cy / static_cast<double>(bgr_frame.rows), 0.0, 1.0));
      res.aruco_yaw_deg = static_cast<float>(compute_marker_yaw_deg(c[1].x - c[0].x, c[1].y - c[0].y));
      double perim = 0.0;
      for (int k = 0; k < 4; ++k) {
        perim += cv::norm(c[k] - c[(k + 1) % 4]);
      }
      res.aruco_size_px = static_cast<float>(perim * 0.25);
      res.selected_corners = c;
    }
  } else {
    res.raw_aruco_id = -1;
    res.aruco_id = aruco_debouncer_.update(-1);
    res.marker_type = MarkerType::NONE;
  }

  // 3. Deteksi 1 Warna Garis Jalur Utama pada ROI lantai
  const cv::Rect roi = compute_line_roi(bgr_frame.size());
  if (config_.line_mode == LineMode::DARK_GRAYSCALE) {
    cv::Mat gray_roi = gray_buf_(roi);
    cv::GaussianBlur(gray_roi, blur_buf_, cv::Size(5, 5), 0);
    cv::adaptiveThreshold(
      blur_buf_, mask_buf_, 255,
      cv::ADAPTIVE_THRESH_MEAN_C,
      cv::THRESH_BINARY_INV,
      config_.adaptive_block_size,
      config_.adaptive_c);
    // Batas atas intensitas gelap agar bayangan terang tidak dianggap garis hitam
    cv::threshold(blur_buf_, dark_cap_buf_, config_.dark_max_gray, 255, cv::THRESH_BINARY_INV);
    cv::bitwise_and(mask_buf_, dark_cap_buf_, mask_buf_);
  } else {
    cv::Mat bgr_roi = bgr_frame(roi);
    cv::GaussianBlur(bgr_roi, blur_buf_, cv::Size(5, 5), 0);
    cv::cvtColor(blur_buf_, hsv_buf_, cv::COLOR_BGR2HSV);
    cv::inRange(
      hsv_buf_,
      cv::Scalar(config_.hsv_h_min, config_.hsv_s_min, config_.hsv_v_min),
      cv::Scalar(config_.hsv_h_max, config_.hsv_s_max, config_.hsv_v_max),
      mask_buf_);
  }

  // Hapus area kotak ArUco dari mask garis (mencegah bingkai hitam ArUco menggeser centroid garis)
  bool aruco_masked_roi = false;
  if (config_.mask_aruco_from_line && !aruco_bboxes.empty()) {
    for (const auto & box : aruco_bboxes) {
      const int pad_x = static_cast<int>(box.width * config_.aruco_mask_padding_ratio);
      const int pad_y = static_cast<int>(box.height * config_.aruco_mask_padding_ratio);
      cv::Rect expanded(box.x - pad_x, box.y - pad_y, box.width + 2 * pad_x, box.height + 2 * pad_y);
      cv::Rect inter = expanded & roi;
      if (inter.area() > 0) {
        aruco_masked_roi = true;
        cv::Rect local_rect(inter.x - roi.x, inter.y - roi.y, inter.width, inter.height);
        mask_buf_(local_rect).setTo(0);
      }
    }
  }

  // Morfologi open + close untuk membuang noise bintik & menutup celah kecil
  cv::morphologyEx(mask_buf_, mask_buf_, cv::MORPH_OPEN, morph_kernel_);
  cv::morphologyEx(mask_buf_, mask_buf_, cv::MORPH_CLOSE, morph_kernel_);

  // Strip baris garis melintang persimpangan (T / +) agar garis vertikal utama tidak ikut ditolak!
  // Jika sebuah baris memiliki lebar piksel putih > max_allowed_width, baris itu adalah garis cabang
  // horizontal persimpangan (atau bayangan penuh), jadi kita nol-kan khusus baris tersebut.
  const int max_allowed_width = static_cast<int>(roi.width * config_.max_line_width_ratio);
  for (int r = 0; r < mask_buf_.rows; ++r) {
    const int row_white = cv::countNonZero(mask_buf_.row(r));
    if (row_white > max_allowed_width) {
      mask_buf_.row(r).setTo(0);
    }
  }

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask_buf_, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  double best_score_contour = 0.0;
  double best_area = 0.0;
  int best_contour_idx = -1;

  for (size_t i = 0; i < contours.size(); ++i) {
    const double area = cv::contourArea(contours[i]);
    if (area < static_cast<double>(config_.min_line_area_px)) {
      continue;
    }
    const cv::Rect bbox = cv::boundingRect(contours[i]);
    if (bbox.width > max_allowed_width) {
      continue;
    }
    // Prioritaskan kontur dekat pusat jalur dibanding bayangan/celah tanah di tepi ROI
    const double cx_est = bbox.x + bbox.width * 0.5;
    const double dist_center = std::fabs(normalize_error_x(cx_est, static_cast<double>(roi.width)));
    const double score = area * (1.0 - 0.55 * dist_center);
    if (score > best_score_contour) {
      best_score_contour = score;
      best_area = area;
      best_contour_idx = static_cast<int>(i);
    }
  }

  if (best_contour_idx >= 0) {
    const cv::Moments m = cv::moments(contours[static_cast<size_t>(best_contour_idx)]);
    if (m.m00 > 1e-3) {
      const double cx_roi = m.m10 / m.m00;
      const double cy_roi = m.m01 / m.m00;
      res.line_detected = true;
      res.line_area_px = static_cast<int>(std::round(best_area));
      res.error_x = static_cast<float>(normalize_error_x(cx_roi, static_cast<double>(roi.width)));
      res.line_centroid_full = cv::Point2f(
        static_cast<float>(roi.x + cx_roi),
        static_cast<float>(roi.y + cy_roi));

      // Deteksi kemiringan 2-titik AMAN (anti salah-baca ArUco / kotak pendek):
      // Hanya aktif jika TIDAK ada ArUco memotong ROI DAN kontur benar-benar memanjang vertikal
      // (height >= 1.5 * width dan height >= 55% tinggi ROI), dibatasi maksimal +-20 deg (+-0.35 rad).
      const cv::Rect best_bbox = cv::boundingRect(contours[static_cast<size_t>(best_contour_idx)]);
      const bool tall_vertical_line =
        (!aruco_masked_roi) &&
        (best_bbox.height >= static_cast<int>(roi.height * 0.55)) &&
        (best_bbox.height >= static_cast<int>(best_bbox.width * 1.5));

      if (tall_vertical_line) {
        contour_mask_buf_.create(mask_buf_.size(), CV_8UC1);
        contour_mask_buf_.setTo(0);
        cv::drawContours(contour_mask_buf_, contours, best_contour_idx, cv::Scalar(255), cv::FILLED);
        const int y_top_end = best_bbox.y + best_bbox.height / 2;
        const int y_bot_start = y_top_end;
        const int y_end = std::min(contour_mask_buf_.rows, best_bbox.y + best_bbox.height);
        if (y_top_end > best_bbox.y + 4 && y_end > y_bot_start + 4) {
          const cv::Moments m_top = cv::moments(contour_mask_buf_.rowRange(best_bbox.y, y_top_end), true);
          const cv::Moments m_bot = cv::moments(contour_mask_buf_.rowRange(y_bot_start, y_end), true);
          if (m_top.m00 > 30.0 && m_bot.m00 > 30.0) {
            const double cx_top = m_top.m10 / m_top.m00;
            const double cy_top = best_bbox.y + (m_top.m01 / m_top.m00);
            const double cx_bot = m_bot.m10 / m_bot.m00;
            const double cy_bot = y_bot_start + (m_bot.m01 / m_bot.m00);
            const double dy = std::max(1.0, cy_bot - cy_top);
            // Negatif = garis miring kiri-atas (hidung miring kanan -> +wz)
            const double theta_e = std::atan2(cx_top - cx_bot, dy);
            res.line_angle_error = static_cast<float>(clamp_val(theta_e, -0.35, 0.35));
          }
        }
      } else {
        res.line_angle_error = 0.0f;
      }
    }
  }

  const bool is_crit_now = res.line_detected &&
    (std::fabs(static_cast<double>(res.error_x)) > config_.critical_error_x_threshold);
  res.critical_deviation = critical_debouncer_.update(is_crit_now);

  return res;
}

void LineArucoDetector::draw_debug_overlay(cv::Mat & bgr_canvas, const DetectionResult & res) const
{
  if (bgr_canvas.empty()) {
    return;
  }
  const cv::Rect roi = compute_line_roi(bgr_canvas.size());
  cv::rectangle(bgr_canvas, roi, cv::Scalar(255, 200, 0), 1);

  const int cx_mid = roi.x + roi.width / 2;
  cv::line(bgr_canvas, cv::Point(cx_mid, roi.y), cv::Point(cx_mid, roi.y + roi.height), cv::Scalar(180, 180, 180), 1);

  if (res.line_detected) {
    const cv::Scalar color = res.critical_deviation ? cv::Scalar(0, 0, 255) : cv::Scalar(0, 255, 0);
    // Gambar vektor arah garis hasil fitLine sepanjang 32 px dari titik hijau
    const float len = 32.0f;
    const float dx = std::sin(res.line_angle_error) * len;
    const float dy = -std::cos(res.line_angle_error) * len;
    cv::line(
      bgr_canvas,
      cv::Point(static_cast<int>(res.line_centroid_full.x - dx), static_cast<int>(res.line_centroid_full.y - dy)),
      cv::Point(static_cast<int>(res.line_centroid_full.x + dx), static_cast<int>(res.line_centroid_full.y + dy)),
      cv::Scalar(0, 255, 255), 2);
    cv::circle(bgr_canvas, res.line_centroid_full, 5, color, -1);
    cv::line(
      bgr_canvas,
      cv::Point(cx_mid, static_cast<int>(res.line_centroid_full.y)),
      cv::Point(static_cast<int>(res.line_centroid_full.x), static_cast<int>(res.line_centroid_full.y)),
      color, 2);
  }

  if (res.aruco_id >= 0 && res.selected_corners.size() == 4) {
    for (int k = 0; k < 4; ++k) {
      cv::line(bgr_canvas, res.selected_corners[k], res.selected_corners[(k + 1) % 4], cv::Scalar(255, 0, 255), 2);
    }
    char buf[96];
    std::snprintf(
      buf, sizeof(buf), "ID %d [%s] %.0fpx yaw:%.0f",
      res.aruco_id, marker_type_to_string(res.marker_type).c_str(), res.aruco_size_px, res.aruco_yaw_deg);
    cv::putText(
      bgr_canvas, buf,
      cv::Point(static_cast<int>(res.selected_corners[0].x), std::max(14, static_cast<int>(res.selected_corners[0].y) - 6)),
      cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(255, 0, 255), 1);
  }

  char hud[128];
  const double deg = static_cast<double>(res.line_angle_error) * (180.0 / 3.14159265358979323846);
  std::snprintf(
    hud, sizeof(hud), "line:%d err:%.2f deg:%.1f aruco:%d",
    res.line_detected ? 1 : 0, res.error_x, deg, res.aruco_id);
  cv::putText(bgr_canvas, hud, cv::Point(6, 16), cv::FONT_HERSHEY_SIMPLEX, 0.43, cv::Scalar(0, 255, 255), 1);
}

}  // namespace myagv_line_vision
