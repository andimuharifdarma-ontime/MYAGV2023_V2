# Output dari line_vision_node (C++ OpenCV: 1 Warna Garis + ArUco DICT_4X4_50)
std_msgs/Header header

# Garis jalur utama (1 warna tunggal)
float32 error_x           # Deviasi centroid garis dari pusat X kamera (-1.0 kiri .. +1.0 kanan)
float32 line_angle_error  # Kemiringan garis atas vs bawah (-1.0 miring kiri atas .. +1.0 miring kanan atas)
bool line_detected        # True jika garis jalur utama valid terdeteksi pada ROI lantai
bool critical_deviation   # True jika |error_x| melampaui ambang kritis >= N frame konsekutif
int32 line_area_px        # Luas kontur garis dalam piksel (diagnostik & kalibrasi)

# Deteksi ArUco Marker (DICT_4X4_50, setelah debouncing konsekutif)
int32 aruco_id            # -1 jika tidak ada marker valid; 0..49 jika terdeteksi stabil
string marker_type        # "NONE", "HOME_BASE", "PLOT_STOP", "INTERSECTION", "HARD_STOP"
float32 aruco_center_x    # Posisi X pusat marker ternormalisasi (-1.0 .. +1.0)
float32 aruco_center_y    # Posisi Y pusat marker ternormalisasi (0.0 atas .. 1.0 bawah ROI)
float32 aruco_yaw_deg     # Orientasi relatif marker pada bidang gambar (derajat, -180 .. +180)
float32 aruco_size_px     # Rata-rata panjang sisi marker dalam piksel (target >= 35 px)

# Metrik performa real-time
float32 vision_fps        # FPS aktual pemrosesan line_vision_node
