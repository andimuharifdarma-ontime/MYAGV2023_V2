#ifndef MYAGV_LINE_VISION__VISION_LOGIC_HPP_
#define MYAGV_LINE_VISION__VISION_LOGIC_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace myagv_line_vision
{

enum class LineMode
{
  DARK_GRAYSCALE,
  HSV_SINGLE_COLOR
};

enum class MarkerType
{
  NONE,
  HOME_BASE,
  PLOT_STOP,
  INTERSECTION,
  HARD_STOP
};

struct IdMappingConfig
{
  int home_id = 0;
  int plot_id_min = 1;
  int plot_id_max = 4;
  int intersection_id_min = 10;
  int intersection_id_max = 18;
  int hard_stop_id = 49;
};

struct VisionConfig
{
  // Mode deteksi 1 warna garis jalur utama
  LineMode line_mode = LineMode::DARK_GRAYSCALE;

  // ROI lantai untuk deteksi garis (fraksi tinggi/lebar frame, 0.0..1.0)
  double line_roi_y_start = 0.45;
  double line_roi_y_end = 0.95;
  double line_roi_x_start = 0.05;
  double line_roi_x_end = 0.95;

  // Parameter mode DARK_GRAYSCALE (lakban hitam pekat doff di lantai semen terang)
  // Pada frame 320x240, block_size=101 (> 2x lebar garis) mencegah tengah garis bolong.
  int adaptive_block_size = 101; // Harus ganjil >= 3
  double adaptive_c = 15.0;      // Offset threshold adaptif (lebih besar = hanya piksel jauh lebih gelap)
  int dark_max_gray = 135;       // Batas atas intensitas gray agar bayangan terang tidak terbaca garis

  // Parameter mode HSV_SINGLE_COLOR (mis. lakban kuning cerah jika lantai gelap)
  int hsv_h_min = 18;
  int hsv_h_max = 38;
  int hsv_s_min = 90;
  int hsv_s_max = 255;
  int hsv_v_min = 90;
  int hsv_v_max = 255;

  // Filter morfologi & geometri kontur garis
  int morph_kernel_size = 5;
  int min_line_area_px = 250;
  double max_line_width_ratio = 0.55;  // Tolak objek/bayangan terlalu lebar (> 55% lebar ROI)

  // Proteksi simpangan kritis (anti jatuh ke petak sawah)
  double critical_error_x_threshold = 0.70;
  int critical_deviation_frames = 3;

  // Parameter deteksi ArUco DICT_4X4_50
  bool mask_aruco_from_line = true;   // Cegah bingkai hitam ArUco menarik centroid garis hitam
  double aruco_mask_padding_ratio = 0.25;
  double min_aruco_size_px = 24.0;
  int aruco_debounce_frames = 2;

  IdMappingConfig id_mapping;
};

inline std::string marker_type_to_string(MarkerType type)
{
  switch (type) {
    case MarkerType::HOME_BASE:
      return "HOME_BASE";
    case MarkerType::PLOT_STOP:
      return "PLOT_STOP";
    case MarkerType::INTERSECTION:
      return "INTERSECTION";
    case MarkerType::HARD_STOP:
      return "HARD_STOP";
    case MarkerType::NONE:
    default:
      return "NONE";
  }
}

inline MarkerType classify_aruco_id(int id, const IdMappingConfig & cfg)
{
  if (id < 0 || id > 49) {
    return MarkerType::NONE;
  }
  if (id == cfg.home_id) {
    return MarkerType::HOME_BASE;
  }
  if (id >= cfg.plot_id_min && id <= cfg.plot_id_max) {
    return MarkerType::PLOT_STOP;
  }
  if (id >= cfg.intersection_id_min && id <= cfg.intersection_id_max) {
    return MarkerType::INTERSECTION;
  }
  if (id == cfg.hard_stop_id) {
    return MarkerType::HARD_STOP;
  }
  return MarkerType::NONE;
}

inline LineMode parse_line_mode(const std::string & mode_str)
{
  if (mode_str == "HSV_SINGLE_COLOR" || mode_str == "hsv_single_color") {
    return LineMode::HSV_SINGLE_COLOR;
  }
  return LineMode::DARK_GRAYSCALE;
}

inline double clamp_val(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}

/// Normalisasi posisi X piksel pada ROI ke rentang [-1.0, +1.0] (negatif = kiri, positif = kanan).
inline double normalize_error_x(double centroid_x, double roi_width)
{
  if (roi_width <= 1.0) {
    return 0.0;
  }
  const double half = roi_width * 0.5;
  return clamp_val((centroid_x - half) / half, -1.0, 1.0);
}

/// Hitung sudut yaw (derajat, [-180, 180]) dari vektor sisi atas ArUco (corner[0] -> corner[1]).
/// 0 deg berarti sisi atas marker sejajar horizontal (menghadap lurus Utara / atas frame).
inline double compute_marker_yaw_deg(double dx, double dy)
{
  constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
  return std::atan2(dy, dx) * kRadToDeg;
}

/// Validasi path perangkat kamera: menolak indeks numerik kosong/mentah seperti "0" (Hard Constraint #3).
inline bool is_valid_camera_device_path(const std::string & path)
{
  if (path.empty()) {
    return false;
  }
  bool all_digits = true;
  for (char c : path) {
    if (c < '0' || c > '9') {
      all_digits = false;
      break;
    }
  }
  if (all_digits) {
    return false;
  }
  return true;
}

/// Debouncer konsekutif untuk ID ArUco: mengembalikan ID hanya setelah terlihat >= required_frames berturut-turut.
class ArucoDebouncer
{
public:
  explicit ArucoDebouncer(int required_frames = 2)
  : required_frames_(std::max(1, required_frames))
  {
  }

  void set_required_frames(int required_frames)
  {
    required_frames_ = std::max(1, required_frames);
    reset();
  }

  void reset()
  {
    candidate_id_ = -1;
    streak_ = 0;
  }

  int update(int raw_id)
  {
    if (raw_id < 0) {
      candidate_id_ = -1;
      streak_ = 0;
      return -1;
    }
    if (raw_id == candidate_id_) {
      ++streak_;
    } else {
      candidate_id_ = raw_id;
      streak_ = 1;
    }
    if (streak_ >= required_frames_) {
      return candidate_id_;
    }
    return -1;
  }

private:
  int required_frames_;
  int candidate_id_ = -1;
  int streak_ = 0;
};

/// Debouncer boolean konsekutif (dipakai untuk proteksi simpangan lateral kritis >= N frame).
class BoolDebouncer
{
public:
  explicit BoolDebouncer(int required_frames = 3)
  : required_frames_(std::max(1, required_frames))
  {
  }

  void set_required_frames(int required_frames)
  {
    required_frames_ = std::max(1, required_frames);
    reset();
  }

  void reset() { streak_ = 0; }

  bool update(bool condition)
  {
    if (condition) {
      ++streak_;
    } else {
      streak_ = 0;
    }
    return streak_ >= required_frames_;
  }

private:
  int required_frames_;
  int streak_ = 0;
};

}  // namespace myagv_line_vision

#endif  // MYAGV_LINE_VISION__VISION_LOGIC_HPP_
