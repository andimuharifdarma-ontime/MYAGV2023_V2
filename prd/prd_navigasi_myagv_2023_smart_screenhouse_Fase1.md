# Product Requirements Document (PRD)
## Sistem Navigasi Hybrid Static-Visual myAGV 2023 pada Smart Screenhouse 2x2 Tanpa Sekat

**Versi Dokumen:** 1.1 (Arsitektur Hybrid C++/Python — Peta 2x2 Vertikal, 1 Warna Garis + ArUco `DICT_4X4_50`)  
**Target Platform:** Elephant Robotics myAGV 2023 (Raspberry Pi 4)  
**Tujuan Dokumen:** Menjadi *Single Source of Truth* dan batasan ketat (*guardrails*) bagi AI Engineering Agent (Antigravity) agar pengembangan kode tetap akurat, ringan, aman terhadap perangkat keras, dan tidak keluar dari ruang lingkup proyek.

---

## 1. Latar Belakang & Tujuan Proyek
Robot **myAGV 2023** akan dioperasikan secara otonom di dalam **Smart Screenhouse** pembibitan padi yang memiliki tata letak **kuadran 2x2 memanjang vertikal (*portrait*)** (4 petak/tray sawah) dengan jalur jalan di pinggir (keliling) dan jalan tengah yang saling menyilang.

### Tantangan Lapangan
1. **Tanpa Sekat Fisik pada Petak Sawah:** Keempat petak sawah tidak memiliki dinding pembatas di sisi kiri dan kanannya (sesuai arahan proyek).
2. **Dinding Luar Berbahan *Insect Net*:** Sinar 2D LiDAR menembus jaring luar sehingga lokalisasi berbasis LiDAR murni tidak akurat dan rentan menyebabkan *odometry drift* (robot berisiko jatuh ke petak sawah).
3. **Pencahayaan Matahari Sangat Dinamis:** Intensitas cahaya di dalam *screenhouse* berubah drastis dari pagi, siang terik, hingga sore mendung sehingga skema lakban multi-warna (3–4 warna HSV) rentan gagal kalibrasi dan salah deteksi.
4. **Posisi Kamera Bawaan:** Kamera CSI bawaan (`ov5647`) menghadap lurus ke depan sehingga memiliki *blind spot* lantai sejauh 25–30 cm di depan bumper.

### Solusi Arsitektur (Dual-Camera Hybrid Navigation: 1 Garis + ArUco)
* Menggunakan **Kamera Tambahan (USB Webcam - Mata ke-2)** yang diarahkan miring/tegak ke lantai sebagai pemandu jalur utama (**1 Warna Garis Jalan** + **ArUco Marker `DICT_4X4_50`** untuk identitas mutlak titik berhenti dan persimpangan).
* Menggunakan **Kamera Bawaan (CSI `ov5647` - Mata ke-1)** khusus untuk pandangan depan (monitoring/inspeksi visual/deteksi rintangan depan).
* Menggunakan arsitektur **Finite State Machine (FSM) + Graph Shortest-Path Routing (Dijkstra)** di atas peta logis 2x2 vertikal berbasis ID ArUco agar robot mengetahui posisi absolutnya (anti-salah hitung petak), otomatis memilih rute tercepat ke tray/petak tujuan mana pun, berbelok $90^\circ$ di persimpangan tanpa memotong sudut, serta berhenti presisi di titik inspeksi.

---

## 2. ATURAN KERAS & BATASAN AI (HARD CONSTRAINTS FOR ANTIGRAVITY)
AI **WAJIB** mematuhi aturan di bawah ini tanpa pengecualian:

1. **DILARANG MENYENTUH `GPIO21`:** Pin `GPIO21` terhubung ke kipas pendingin sistem. Dilarang menulis kode inisialisasi, pembacaan, pengubahan *state*, maupun pemanggilan `GPIO.cleanup()` global yang dapat mematikan `GPIO21`.
2. **KAMERA CSI `ov5647` WAJIB `camera_ros`:** Dilarang keras mengakses kamera CSI `ov5647` menggunakan `v4l2`, `v4l2_camera`, atau `cv2.VideoCapture()` secara langsung. Kamera CSI hanya boleh diakses melalui node/topik **`camera_ros`**.
3. **AKSES USB WEBCAM ANTI-KONFLIK:** Dilarang melakukan *hardcode* indeks kamera seperti `cv2.VideoCapture(0)` untuk USB Webcam karena berbenturan dengan *device node* internal `libcamera`/CSI. Wajib menggunakan parameter konfigurasi berbasis path permanen (`/dev/v4l/by-id/...`) atau *udev symlink* (misal `/dev/video_line_cam`).
4. **PROTOKOL MOTOR `/dev/ttyAMA2`:** Komunikasi ke Motor MCU wajib mempertahankan port `/dev/ttyAMA2` dengan **protokol serial 6-byte**. Dilarang mengubah baudrate, port, atau mengganti ke driver standar lain tanpa verifikasi.
5. **ANTI-OVERLOAD RASPBERRY PI 4:**
   * **DILARANG** menggunakan *Deep Learning* (YOLO, TensorFlow, PyTorch, dll.) untuk deteksi garis jalan maupun marker lantai.
   * **DILARANG** menjalankan *Real-Time SLAM Mapping* berat secara terus-menerus selama misi patroli.
   * Pemrosesan lantai wajib menggunakan **OpenCV klasik C++** (1 warna garis jalur via *Grayscale/Adaptive Threshold* atau *Single-Color HSV* + *Centroid/Moments*, serta deteksi **ArUco `DICT_4X4_50`** via *adaptive thresholding*) pada resolusi default **320x240 piksel (15–20 FPS)** (dengan opsi konfigurasi hingga `640x480` hanya jika jarak kamera memerlukan piksel ArUco lebih besar, selama beban CPU tetap dalam batas).
6. **SAFETY WATCHDOG WAJIB:** Jika skrip/node navigasi *crash*, simpangan garis melewati ambang kritis, kehilangan deteksi garis lebih dari 1.0 detik saat `LANE_FOLLOWING`, atau kehilangan koneksi kontrol, sistem wajib segera mengirim perintah berhenti penuh (`vx=0, vy=0, wz=0`) ke `/dev/ttyAMA2`.

---

## 3. Spesifikasi Perangkat Keras & Pemetaan Port

| Komponen | Alamat / Port / Pin | Driver / Protokol | Status & Aturan Akses |
| :--- | :--- | :--- | :--- |
| **Host Raspberry Pi 4** | `192.168.100.109` | SSH (`user: myagv2023`) | Target deployment & eksekusi |
| **Motor MCU (Mecanum)** | `/dev/ttyAMA2` | Serial **Protokol 6-byte** | Akses eksklusif oleh node driver motor |
| **Kamera 1 (Depan / Bawaan)** | Port CSI (`ov5647`) | **`camera_ros`** (libcamera) | **Bukan `v4l2`**. Untuk pandangan depan/monitoring |
| **Kamera 2 (Lantai / Baru)** | Port USB (Webcam) | `v4l2` / OpenCV (`MJPG`) | Path wajib via `/dev/v4l/by-id/...` `[TBD: Cek ID di Pi]` |
| **Kipas Pendingin** | `GPIO21` | Hardware/System Daemon | **READ-ONLY / DILARANG DISENTUH** |
| **LiDAR 2D** *(Opsional)* | `[TBD: Verifikasi Port]` | Serial / ROS Driver | Hanya untuk *Emergency Obstacle Stop* jika diaktifkan |

---

## 4. Arsitektur Dual-Camera (Pembagian Tugas & Budget Resource)

| Aspek | Kamera 1: CSI `ov5647` (Mata ke-1) | Kamera 2: USB Webcam (Mata ke-2) |
| :--- | :--- | :--- |
| **Posisi Fisik** | Tertanam di *casing* depan (menghadap lurus ke depan) | Dipasang tambahan menghadap ke lantai (miring $45^\circ\text{--}60^\circ$ atau $90^\circ$ ke bawah) |
| **Fungsi Utama** | Monitoring visual depan, pengecekan kondisi *screenhouse*, dokumentasi saat berhenti | **Navigasi Inti:** Membaca 1 warna garis jalur utama dan mendeteksi **ArUco Marker (`DICT_4X4_50`)** untuk persimpangan & titik henti |
| **Resolusi & FPS** | Rendah/On-demand (maks. `640x480` @ 10 FPS atau aktif saat *IDLE/INSPECT*) | Default `320x240` @ 15–20 FPS (format `MJPG` hemat bandwidth USB; dapat diatur di YAML) |
| **Region of Interest (ROI)** | Full frame (opsional) | Potongan area lantai untuk garis jalan + area baca ArUco, membuang gangguan latar petak sawah |

---

## 5. Spesifikasi Lingkungan Fisik & Skema Marka Lantai

### 5.1 Tata Letak *Screenhouse* (Kuadran 2x2 — Orientasi Vertikal / *Portrait*)
* Bangunan *screenhouse* berbentuk **memanjang vertikal (*portrait*, BUKAN horizontal)** terdiri dari **4 Petak/Tray Sawah** (Petak 1 Kiri-Atas, Petak 2 Kanan-Atas, Petak 3 Kiri-Bawah, Petak 4 Kanan-Bawah) tanpa dinding pembatas samping.
* Jalur robot terdiri dari **Jalan Pinggir** (keliling 4 sisi dengan koridor vertikal kiri/kanan lebih panjang daripada sisi atas/bawah) dan **Jalan Tengah Menyilang** (vertikal panjang + horizontal pendek), membentuk tepat **9 simpul sudut/persimpangan** (`ID 10–18`):

```text
[10]────────[11]────────[12]
 │           │           │
 │           │           │
[1] PETAK 1  │  PETAK 2 [2]
 │           │           │
 │           │           │
[13]────────[14]────────[15]
 │           │           │
 │           │           │
[3] PETAK 3  │  PETAK 4 [4]
 │           │           │
 │           │           │
[16]───[0]──[17]────────[18]
       Home
```
*(Posisi aktual titik berhenti `[1]–[4]`, titik `[0]` Home, serta panjang nyata tiap segmen dalam meter didefinisikan fleksibel di `config/map_2x2.yaml`.)*

### 5.2 Skema Marka Lantai: 1 Warna Garis Jalan + ArUco Marker (`DICT_4X4_50`)
Untuk menghindari "neraka kalibrasi" multi-warna di bawah cahaya matahari *screenhouse* yang berubah drastis, sistem menggunakan **hanya 1 warna garis jalur utama** dipadukan dengan **ArUco Marker `DICT_4X4_50`** yang bekerja dengan *adaptive thresholding* hitam-putih lokal (tahan terik maupun mendung) dan memberi identitas mutlak pada setiap titik.

#### A. Garis Jalur Utama (1 Warna Tunggal Kontras Tinggi)
* Ditempel memanjang tepat di tengah jalan pinggir dan jalan tengah.
* **Pilihan Warna (Konfigurabel via `config/vision_params.yaml`):**
  * **Mode Utama (`DARK_GRAYSCALE` — Disarankan untuk lantai semen terang):** Lakban **Hitam Pekat (doff/matte)** dideteksi dengan *Grayscale + Adaptive Threshold* sehingga hampir kebal terhadap perubahan cahaya matahari tanpa kalibrasi HSV rumit.
  * **Mode Alternatif (`HSV_SINGLE_COLOR` — Jika lantai gelap/basah):** Lakban **Kuning Cerah (doff/matte)** dideteksi dengan **1 rentang HSV tunggal** yang mudah dijaga kestabilannya.
* **Perilaku Robot:** Menjaga *centroid* garis jalur selalu berada di tengah sumbu-X frame USB Webcam menggunakan kontroler PID (mengatur kecepatan geser samping `vy` dan rotasi `wz` roda Mecanum).
* **Proteksi Anti-Jatuh ke Petak Sawah (Tanpa Multi-Warna):**
  * Jika simpangan lateral kritis (`|error_x| > critical_error_x_threshold` selama $\ge 3$ frame konsekutif) **atau** garis hilang (`line_detected == False`) lebih dari `1.0` detik saat `LANE_FOLLOWING`, robot langsung memicu **`EMERGENCY_STOP`** (`0, 0, 0`).

#### B. ArUco Marker (`DICT_4X4_50`) untuk Titik Berhenti & Persimpangan
* **Kamus:** `cv::aruco::DICT_4X4_50` (4×4 bit internal + 1 sel bingkai hitam = 6×6 sel; ukuran kotak besar sehingga tahan *motion blur* dan terbaca ringan bahkan di resolusi `320x240`).
* **Spesifikasi Cetak & Pemasangan Fisik:**
  * Ukuran cetak **5×5 cm hingga 10×10 cm** (disarankan **5×5 cm** atau **6×6 cm** untuk kamera lantai rendah ~10–18 cm agar sudut marker tidak terpotong frame) pada **stiker vinyl doff/matte *opaque*** (dilarang *glossy*).
  * Wajib menyertakan **bingkai putih (*quiet zone*) minimal 1 sel penuh (1,0–1,5 cm)** di sekeliling kotak hitam ArUco agar kontur marker tidak pernah menyatu dengan garis jalan.
  * Ukuran proyeksi marker pada frame kamera diusahakan minimal **35×35 piksel** agar deteksi `DICT_4X4_50` konsisten.
* **Konvensi Pemetaan ID ArUco (Dikonfigurasi di `config/map_2x2.yaml`):**

| Rentang ID ArUco | Kategori (`marker_type`) | Lokasi / Fungsi di Peta 2x2 Vertikal |
| :---: | :--- | :--- |
| **`ID 0`** | `HOME_BASE` | Titik Awal / Parkir / *Start-End* Misi |
| **`ID 1` – `ID 4`** | `PLOT_STOP` | Titik Henti Inspeksi Mutlak: **`ID 1` = Petak/Tray 1**, **`ID 2` = Petak/Tray 2**, **`ID 3` = Petak/Tray 3**, **`ID 4` = Petak/Tray 4** (anti-salah hitung) |
| **`ID 10` – `ID 18`** | `INTERSECTION` | 9 Simpul Persimpangan & Sudut 2x2 Vertikal (`ID 10` Kiri-Atas, `ID 11` Simpang-T Atas, `ID 12` Kanan-Atas, `ID 13` Simpang-T Kiri, **`ID 14` Simpang-4 Pusat Tengah**, `ID 15` Simpang-T Kanan, `ID 16` Kiri-Bawah, `ID 17` Simpang-T Bawah, `ID 18` Kanan-Bawah) |
| **`ID 49`** *(Opsional)* | `HARD_STOP` | Penanda Batas Akhir / Ujung Buntu (langsung memicu `EMERGENCY_STOP`) |

---

## 6. Arsitektur Perangkat Lunak, Graph Routing & Finite State Machine (FSM)

### 6.1 Pemetaan Node Modular & Bahasa Pemrograman (Arsitektur Hybrid C++ / Python)
Sistem dibangun secara modular menggunakan **Arsitektur Hybrid** untuk memaksimalkan efisiensi CPU/determinisme *real-time* di Raspberry Pi 4 sekaligus kecepatan tuning logika di lapangan:
1. `motor_bridge_node` (**C++ / `rclcpp`**): Menerjemahkan perintah kecepatan (`/cmd_vel` dengan komponen `vx`, `vy`, `wz`) menjadi paket **6-byte** ke `/dev/ttyAMA2`, dilengkapi *timeout watchdog* 500 ms yang deterministik tanpa *GC jitter*.
2. `line_vision_node` (**C++ / `rclcpp` + OpenCV C++ `cv::aruco`**): Membaca frame dari **USB Webcam (Kamera 2)**, mendeteksi **1 warna garis jalan** (mode `DARK_GRAYSCALE` atau `HSV_SINGLE_COLOR`) dan **ArUco Marker (`DICT_4X4_50`)** dengan *debouncing* konsekutif, lalu mempublikasikan:
   * `error_x` (deviasi garis jalur utama dari pusat kamera, rentang `-1.0` hingga `1.0`).
   * `line_detected` (boolean keberadaan garis jalur).
   * `aruco_id` (integer ID `0..49`, atau `-1` jika tidak ada marker valid).
   * `marker_type` (`NONE`, `HOME_BASE`, `PLOT_STOP`, `INTERSECTION`, `HARD_STOP`).
   * `aruco_center_x`, `aruco_center_y`, `aruco_yaw_deg` (posisi & orientasi relatif marker untuk presisi berhenti dan pelurusan).
3. `front_camera_node` (**C++ bawaan `camera_ros`**): Menjalankan **`camera_ros`** untuk CSI `ov5647` (terisolasi dari logika kontrol roda agar kegagalan kamera depan tidak menghentikan sistem navigasi).
4. `mission_fsm_node` (**Python / `rclpy`**): Otak utama yang memuat peta graf vertikal `config/map_2x2.yaml` (berisi arah kompas `UTARA/TIMUR/SELATAN/BARAT` dan jarak fisik antar-ID), menjalankan **Graph Shortest-Path (Dijkstra + penalti belok $90^\circ$)** dalam `< 0,1 ms` untuk memilih rute tercepat ke tray/petak tujuan mana pun (beserta *auto re-route* jika baca ID tak terduga), dan mengeksekusi *Finite State Machine*.
5. *Utility* Kalibrasi Visi & Generator Stiker ArUco (**Python + OpenCV**): Alat kalibrasi ambang 1 warna garis (`config/vision_params.yaml`) serta generator file PDF siap cetak stiker ArUco `DICT_4X4_50` ukuran 5–10 cm lengkap dengan *quiet zone* putih.

### 6.2 Alur Finite State Machine (FSM)
* **`IDLE`**: Robot diam, seluruh motor berhenti (`0, 0, 0`), menunggu perintah mulai misi (misal: Patroli Petak `1 → 2 → 3 → 4` atau rute tercepat ke petak tertentu seperti Tray 2).
* **`LANE_FOLLOWING`**: Robot maju dengan kecepatan rendah-stabil (`vx` konstan, misal `0.10–0.15 m/s`). Kontroler PID menghitung `vy` (strafing) dan `wz` (rotasi) dari `error_x` garis jalur utama.
* **`INTERSECTION_TURN`**: Dipicu saat terdeteksi `aruco_id` berkategori `INTERSECTION` (`ID 10..18`) di luar masa *cooldown* ID tersebut. FSM membandingkan `current_heading` dengan arah menuju simpul berikutnya dari hasil rute **Dijkstra** (`config/map_2x2.yaml`) untuk menentukan aksi (**LURUS**, **BELOK KIRI $90^\circ$**, atau **BELOK KANAN $90^\circ$**). Jika harus berbelok, robot maju sejarak *offset* ke pusat simpangan, berhenti sesaat, memutar bodi $90^\circ$ di tempat (*spin in-place*) hingga garis jalur baru terkunci di tengah frame, memperbarui `current_heading`, lalu kembali ke `LANE_FOLLOWING`.
* **`STOP_AND_INSPECT`**: Dipicu saat terdeteksi `aruco_id` berkategori `PLOT_STOP` (`ID 1..4`) yang cocok dengan petak target aktif. Identitas petak diambil langsung secara mutlak dari `aruco_id` (anti-salah hitung). Robot berhenti presisi (`0, 0, 0`), menjalankan aksi inspeksi (atau mengirim event kedatangan ke Jetson Nano pada Tahap 2), lalu maju melewati marker (dengan *cooldown* per-ID) menuju target berikutnya atau kembali ke `IDLE`.
* **`EMERGENCY_STOP`**: Dipicu jika `|error_x|` melampaui ambang kritis ($\ge 3$ frame), atau `line_detected == False` lebih dari `1.0` detik saat `LANE_FOLLOWING`, atau terdeteksi `ID 49` (`HARD_STOP`), atau ada rintangan mendadak/perintah *stop* manual. Roda langsung dikunci mati.

---

## 7. Persyaratan Non-Fungsional & Target Performa
* **Batas Beban CPU Raspberry Pi 4:** Total penggunaan CPU saat navigasi aktif harus dijaga di bawah **70%** agar tidak terjadi *thermal throttling*.
* **Kecepatan Aman Lorong Sempit:** Kecepatan linear maksimum (`vx_max`) dibatasi secara perangkat lunak (misal $\le 0.20\text{ m/s}$) agar kamera 15–20 FPS tidak mengalami *motion blur* saat membaca ArUco `DICT_4X4_50`.
* **Konfigurasi Tanpa Ubah Kode:** Seluruh parameter sensitif (mode garis & ambang *threshold*/HSV tunggal, parameter detector ArUco, graf vertikal `config/map_2x2.yaml` termasuk panjang segmen & penalti belok, nilai PID `Kp/Ki/Kd`, `critical_error_x_threshold`, `vx_max`, dan `camera_device_path`) wajib dipisahkan dalam file `.yaml` agar mudah dikalibrasi ulang di dalam *screenhouse*.
* **Debouncing & Cooldown per-ID ArUco:** Wajib ada validasi jumlah frame berturut-turut (misal minimal 2–3 frame konsekutif untuk `aruco_id` yang sama) serta *cooldown* berbasis ID/jarak agar marker yang baru dilewati tidak memicu transisi ulang dua kali.

---

## 8. Tahapan Implementasi & Kriteria Penerimaan (Milestones)

### Fase 1: Verifikasi Port & Kalibrasi Perangkat Keras
* **Tugas:** Verifikasi `/dev/ttyAMA2` (uji maju/mundur/strafing/stop dengan protokol 6-byte), identifikasi path permanen USB Webcam (`/dev/v4l/by-id/`), dan pastikan `camera_ros` untuk `ov5647` dapat berjalan tanpa mengganggu `GPIO21`.
* **Kriteria Lulus:** Robot merespons perintah gerak via serial 6-byte dengan *watchdog* aktif; kedua kamera terdeteksi tanpa konflik port.

### Fase 2: Kalibrasi 1 Warna Garis & Uji Deteksi ArUco `DICT_4X4_50` (Robot Diam & Dorong Pelan)
* **Tugas:** Membuat alat kalibrasi garis tunggal & generator stiker ArUco `DICT_4X4_50` (5–10 cm doff/matte + *quiet zone* putih), lalu menguji `line_vision_node` (C++) membaca garis jalur serta seluruh ID ArUco (`0`, `1–4`, `10–18`) pada kondisi cahaya terang dan mendung di *screenhouse*.
* **Kriteria Lulus:** `line_vision_node` mempublikasikan `error_x`, `line_detected`, dan `aruco_id` secara stabil di $\ge 15\text{ FPS}$ tanpa salah baca ID dengan beban CPU node di bawah 20%.

### Fase 3: Uji Gerak Lurus, Graph Routing Vertikal & Manuver Persimpangan (`LANE_FOLLOWING` + `INTERSECTION_TURN`)
* **Tugas:** Tuning PID `vy`/`wz` agar myAGV berjalan lurus di tengah garis jalur utama, verifikasi `EMERGENCY_STOP` saat simpangan kritis/garis hilang, dan uji rute tercepat Dijkstra serta belok $90^\circ$ di simpul ArUco `ID 10–18` peta 2x2 vertikal tanpa keluar batas jalan.
* **Kriteria Lulus:** Simpangan lateral roda terjaga kurang dari 3 cm dari garis tengah; tidak ada *corner cutting* di persimpangan 2x2 vertikal; *watchdog* berhenti bekerja deterministik.

### Fase 4: Integrasi Titik Henti ArUco (`ID 1–4`) & Misi Penuh 4 Petak
* **Tugas:** Mengintegrasikan deteksi ArUco `ID 1–4` (`STOP_AND_INSPECT`) untuk berhenti presisi di 4 petak sawah dengan identitas mutlak, uji rute langsung ke tray tertentu (mis. rute tercepat ke Tray 2), serta menghubungkan pemicu aksi inspeksi.
* **Kriteria Lulus:** Robot menyelesaikan 1 siklus penuh (Petak `1 → 2 → 3 → 4`) maupun rute tercepat ke petak tertentu secara otonom tanpa salah hitung petak, tanpa keluar jalur, dan berhenti akurat di seluruh titik inspeksi.

---

## 9. Hal di Luar Ruang Lingkup (Out of Scope)
* Pembuatan/pelatihan model AI *Object Detection* (YOLO/CNN) untuk navigasi jalan.
* Pemetaan 3D atau *Full SLAM Navigation Stack* (`Nav2` penuh dengan *costmap* dinamis berat) sebagai pemandu utama.
* Modifikasi *firmware* internal Motor MCU atau pengubahan rangkaian kipas `GPIO21`.