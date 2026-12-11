# Rencana Implementasi Bertahap — myAGV 2023 Smart Screenhouse (V.2.0)

Dokumen ini merancang peta jalan implementasi (*phased execution plan*) dari nol hingga operasi otonom penuh di lapangan untuk **Elephant Robotics myAGV 2023 (Raspberry Pi 4)** di dalam **Smart Screenhouse 2×2 berorientasi vertikal (*portrait*) tanpa sekat**, yang terhubung ke **NVIDIA Jetson Nano** via **MQTT over Ethernet LAN (`eth0`)**.

---

## Goal Description

Membangun sistem navigasi dan orkestrasi misi dua tahap yang **ringan di Raspberry Pi 4**, **tahan perubahan cahaya matahari *screenhouse***, dan **aman terhadap perangkat keras**:

1. **Tahap 1 — Navigasi Otonom *Standalone* (Hybrid C++ / Python):**
   * **1 Warna Garis Jalan** (`DARK_GRAYSCALE` lakban hitam doff *atau* `HSV_SINGLE_COLOR` kuning cerah) + **ArUco Marker `DICT_4X4_50`** (identitas mutlak untuk Home `ID 0`, Tray/Petak `ID 1–4`, 9 simpul persimpangan 2×2 vertikal `ID 10–18`, dan opsional batas akhir `ID 49`).
   * **Graph Shortest-Path (Dijkstra + penalti belok $90^\circ$)** pada `config/map_2x2.yaml` agar myAGV otomatis menghitung rute tercepat ke tray tujuan mana pun (mis. langsung ke Tray 2) serta mendukung *auto re-route*.
   * **Arsitektur Hybrid:** C++ (`rclcpp` + OpenCV C++) untuk `motor_bridge_node` & `line_vision_node`; C++ bawaan `camera_ros` untuk CSI `ov5647`; Python (`rclpy`) untuk `mission_fsm_node` & *field tooling*.
2. **Tahap 2 — Protokol MQTT Dua Arah via Ethernet LAN (`eth0`) dengan Jetson Nano:**
   * `mqtt_bridge_node` (Python `rclpy` + `paho-mqtt`, non-blocking thread) terhubung ke broker Mosquitto di Jetson Nano dengan IP statis `eth0`, LWT (`ONLINE`/`OFFLINE`), validasi skema JSON, penolakan pesan *retained* pada `cmd/*`, deduplikasi `msg_id`, sinkronisasi `STOP_AND_INSPECT`, dan *Emergency Stop* `< 100 ms`.

### Guardrails Mutlak (Berlaku di Semua Fase)
> [!CAUTION]
> * **DILARANG MENYENTUH `GPIO21`** (kipas pendingin sistem) — termasuk melarang `GPIO.cleanup()` global.
> * **Kamera CSI `ov5647` WAJIB via `camera_ros`** — dilarang via `v4l2` atau `cv2.VideoCapture`.
> * **USB Webcam WAJIB via path permanen** (`/dev/v4l/by-id/...` atau udev symlink `/dev/video_line_cam`), dilarang *hardcode* indeks `0`.
> * **Motor MCU WAJIB via `/dev/ttyAMA2` protokol serial 6-byte** + *watchdog* 500 ms.
> * **Anti-Overload Raspberry Pi 4:** Nol Deep Learning, nol SLAM real-time, total CPU `< 70%` (`line_vision_node < 20%`, `mqtt_bridge_node < 5%`).

---

## User Review Required

> [!WARNING]
> **Sinkronisasi File PRD Fase 1:** Saat pemeriksaan workspace, file [prd_navigasi_myagv_2023_smart_screenhouse_Fase1.md](../prd/prd_navigasi_myagv_2023_smart_screenhouse_Fase1.md) di disk kembali ke buffer v1.0 (skema 4 warna), sedangkan [prd_protokol_mqtt_jetson_myagv_2023_Fase2.md](../prd/prd_protokol_mqtt_jetson_myagv_2023_Fase2.md) sudah di **v1.1 (Peta 2×2 Vertikal + 1 Garis + ArUco `DICT_4X4_50` + Dijkstra)**.
> Rencana ini mengacu penuh pada **keputusan final v1.1**. Setelah rencana disetujui, langkah pertama di Fase 0 adalah menyelaraskan ulang PRD Fase 1 ke v1.1 (pastikan tab editor di-reload agar tidak menimpa balik).

> [!IMPORTANT]
> **Audit Perangkat Keras `ssh myagv` Sebelum Coding Motor & Visi:** Karena workspace lokal saat ini baru berisi folder `prd/` dan `plans/`, **Fase 0** akan melakukan inspeksi *read-only* pada Raspberry Pi 4 (`ssh myagv` / `192.168.100.109`) untuk memastikan:
> 1. Distro ROS 2 (mis. Humble/Jazzy) & versi OpenCV C++ (`cv::aruco::ArucoDetector` vs API lama).
> 2. Spesifikasi eksak protokol serial **6-byte** `/dev/ttyAMA2` (baudrate, byte header, rentang nilai `vx/vy/wz`, formula checksum) dari driver/skrip referensi myAGV yang sudah ada di Pi 4.
> 3. Path permanen `/dev/v4l/by-id/...` untuk USB Webcam lantai dan status paket `camera_ros`.

---

## Open Questions

Mohon konfirmasi 4 detail berikut (boleh dijawab sekarang atau diisi saat Fase 0/1.2):

1. **Warna Lantai & Pilihan 1 Warna Garis:** Apakah lantai *screenhouse* berwarna semen/beton terang (disarankan lakban **Hitam Pekat doff** — mode `DARK_GRAYSCALE`), atau gelap/basah (lakban **Kuning Cerah** — mode `HSV_SINGLE_COLOR`)?
2. **Posisi Titik Inspeksi Tray 1–4 & Panjang Lorong:** Pada denah 2×2 vertikal, apakah titik berhenti `ID 1–4` diletakkan di **lorong pinggir kiri/kanan** atau **lorong tengah vertikal**? Berapa perkiraan panjang koridor vertikal & horizontal (dalam meter) untuk bobot awal `config/map_2x2.yaml`?
3. **IP Statis Ethernet (`eth0`) untuk Fase 2:** Apakah sudah ditentukan IP statis `eth0` untuk Jetson Nano & Raspberry Pi 4 (misal subnet terpisah `10.10.10.10` untuk Jetson & `10.10.10.20` untuk Pi 4 agar tidak bentrok dengan Wi-Fi `192.168.100.109`)?
4. **Status myAGV Saat Ini:** Apakah myAGV sudah menyala & USB Webcam lantai sudah terpasang sehingga kita bisa langsung mulai **Fase 0** (inspeksi via `ssh myagv`) begitu rencana ini disetujui?

---

## Arsitektur Sistem & Alur Fase Pengerjaan

### Peta Jalan Fase (End-to-End)

```mermaid
flowchart TD
    F0["Fase 0: Audit Pi 4 (ssh myagv), Sync PRD v1.1 & Scaffold ROS 2"]
    F11["Fase 1.1: motor_bridge_node (C++) + Watchdog 500ms & udev USB Cam"]
    F12["Fase 1.2: Generator ArUco PDF, Kalibrasi 1 Garis & line_vision_node (C++)"]
    F13["Fase 1.3: Graph Router Dijkstra (Peta 2x2 Vertikal) & Uji Jalan + Belok 90°"]
    F14["Fase 1.4: Integrasi STOP_AND_INSPECT (ID 1-4), camera_ros & Uji 4 Petak Standalone"]
    F21["Fase 2.1: Setup Ethernet eth0 Statis, Mosquitto Jetson & mqtt_bridge_node (LWT/Heartbeat)"]
    F22["Fase 2.2: Kontrak JSON, Validasi, Anti-Retained, Dedup & Uji E-Stop < 100ms"]
    F23["Fase 2.3: Uji Handshake End-to-End 4 Petak + Simulasi Gangguan (eth0/Timeout)"]

    F0 --> F11 --> F12 --> F13 --> F14 --> F21 --> F22 --> F23
```

### Arsitektur Node ROS 2 Hybrid (C++ & Python)

```mermaid
flowchart LR
    subgraph Jetson["NVIDIA Jetson Nano (eth0 Statis)"]
        Broker["Mosquitto MQTT Broker :1883"]
        AI["Koordinator Misi & AI Inspeksi"]
        AI <--> Broker
    end

    subgraph Pi4["Raspberry Pi 4 — myAGV 2023"]
        MQTT["mqtt_bridge_node (Python / paho-mqtt)"]
        FSM["mission_fsm_node + Dijkstra (Python / rclpy)"]
        VIS["line_vision_node (C++ / OpenCV + ArUco)"]
        MOT["motor_bridge_node (C++ / Watchdog 500ms)"]
        CSI["front_camera_node (C++ / camera_ros)"]

        Broker <-->|"Ethernet LAN eth0 (JSON)"| MQTT
        MQTT <-->|"Internal ROS Topics"| FSM
        VIS -->|"/agv/line_vision"| FSM
        FSM -->|"/cmd_vel"| MOT
        MOT -->|"Serial 6-byte"| MCU["/dev/ttyAMA2 (Motor MCU)"]
        USBCam["USB Webcam (/dev/video_line_cam)"] --> VIS
        CSICam["CSI ov5647"] --> CSI
    end
```

---

## Proposed Changes

Seluruh kode dikembangkan secara terstruktur di workspace lokal ini (lalu di-*sync* via `rsync` ke `ssh myagv` dan di-*build* dengan `colcon build` di Raspberry Pi 4).

### Struktur Repository Workspace
```text
NEW VERSION MYAGV V.2.0/
├── plans/
│   └── implementation_plan_myagv_2023_v2.md
├── prd/
│   ├── prd_navigasi_myagv_2023_smart_screenhouse_Fase1.md
│   └── prd_protokol_mqtt_jetson_myagv_2023_Fase2.md
├── src/
│   ├── myagv_interfaces/      # Custom ROS 2 messages (kontrak internal antar-node)
│   ├── myagv_motor_bridge/    # C++ rclcpp: /cmd_vel -> serial 6-byte + watchdog 500ms
│   ├── myagv_line_vision/     # C++ rclcpp + OpenCV: 1 warna garis + ArUco DICT_4X4_50
│   ├── myagv_mission_fsm/     # Python rclpy: Peta 2x2 vertikal + Dijkstra + FSM
│   ├── myagv_mqtt_bridge/     # Python rclpy + paho-mqtt: Bridge Ethernet LAN <-> FSM
│   └── myagv_bringup/         # Launch files (Tahap 1 Standalone & Tahap 2 Full MQTT)
└── tools/
    ├── generate_aruco_pdf.py  # Generator PDF siap cetak ArUco DICT_4X4_50 (8-10cm + quiet zone)
    ├── calibrate_line.py      # Tool kalibrasi interaktif 1 warna garis -> vision_params.yaml
    ├── mock_jetson_mqtt.py    # Simulator Jetson Nano untuk uji Fase 2.1 - 2.3
    └── deploy_to_pi.sh        # Script rsync lokal -> ssh myagv
```

---

### Fase 0 — Audit Lingkungan Raspberry Pi 4, Sinkronisasi PRD & Scaffold Workspace
* **Tujuan:** Mengunci seluruh informasi perangkat keras/OS di Pi 4 tanpa asumsi dan menyiapkan kerangka package ROS 2.
* **Aktivitas:**
  1. Inspeksi *read-only* via `ssh myagv`: distro ROS 2, versi `g++`/`cmake`/`libopencv-dev`, cek eksistensi `cv::aruco`, cek `/dev/ttyAMA2` & skrip/driver 6-byte bawaan, cek `/dev/v4l/by-id/`, cek `camera_ros`, dan konfirmasi layanan kipas `GPIO21` aktif.
  2. Selaraskan ulang [prd_navigasi_myagv_2023_smart_screenhouse_Fase1.md](../prd/prd_navigasi_myagv_2023_smart_screenhouse_Fase1.md) ke v1.1 agar 100% cocok dengan Fase 2.
  3. Buat package kontrak internal:
     * #### [NEW] `src/myagv_interfaces/msg/LineVision.msg`
       Field: `float32 error_x`, `bool line_detected`, `int32 aruco_id`, `string marker_type`, `float32 aruco_center_x`, `float32 aruco_center_y`, `float32 aruco_yaw_deg`, `float32 vision_fps`.
     * #### [NEW] `src/myagv_interfaces/msg/FsmStatus.msg`
       Field: `string fsm_state`, `string mission_id`, `string mission_status`, `int32 current_plot`, `int32[] remaining_plots`, `int32 last_aruco_id`, `string last_marker_type`, `string error_code`.
     * #### [NEW] `src/myagv_interfaces/msg/MissionCmd.msg`, `InspectCmd.msg`, `EstopCmd.msg`, `ArrivedEvent.msg`
     * #### [NEW] `tools/deploy_to_pi.sh`
* **Exit Gate:** Daftar spesifikasi protokol 6-byte, versi ROS 2/OpenCV, dan path `/dev/v4l/by-id/` terdokumentasi; `myagv_interfaces` sukses `colcon build` di Pi 4.

---

### Fase 1.1 — Driver Motor C++ (`motor_bridge_node`), Watchdog 500 ms & Isolasi Kamera
* **Tujuan:** Membangun fondasi gerak yang 100% aman dan deterministik sebelum navigasi visual diaktifkan.
* **File yang Dibuat:**
  * #### [NEW] `src/myagv_motor_bridge/src/motor_bridge_node.cpp`
    * Membuka `/dev/ttyAMA2` dengan *termios* POSIX murni (tanpa dependensi berat), menerapkan clamping batas aman (`vx_max <= 0.20 m/s`, `vy_max`, `wz_max`).
    * Timer *watchdog* deterministik **500 ms**: jika `/cmd_vel` berhenti datang atau sinyal `SIGINT/SIGTERM` diterima, segera kirim paket berhenti `(0, 0, 0)` berulang kali sebelum keluar.
    * Memisahkan logika *encoding* paket 6-byte ke header/library murni (`protocol_6byte.hpp`) agar dapat diuji unit test.
  * #### [NEW] `src/myagv_motor_bridge/config/motor_params.yaml`
  * #### [NEW] `src/myagv_motor_bridge/test/test_protocol_6byte.cpp`
  * #### [NEW] `src/myagv_bringup/launch/front_camera.launch.py` (wrapper terisolasi `camera_ros` untuk CSI `ov5647`, maks `640x480 @ 10 FPS`, tanpa sentuh `GPIO21`)
  * #### [NEW] `tools/99-myagv-line-cam.rules` (aturan *udev symlink* `/dev/video_line_cam` berdasarkan `idVendor`/`idProduct` hasil Fase 0)
* **Exit Gate:** Uji roda terangkat (*wheels-off-ground*) merespons maju/mundur/strafing/rotasi/stop dengan benar; *watchdog* menghentikan roda `< 500 ms` saat publisher dihentikan; `camera_ros` berjalan tanpa konflik dengan USB Webcam dan `GPIO21` tetap stabil.

---

### Fase 1.2 — Generator Stiker ArUco, Kalibrasi 1 Garis & `line_vision_node` (C++)
* **Tujuan:** Menyediakan persepsi lantai super ringan dan tahan cahaya matahari *screenhouse*.
* **File yang Dibuat:**
  * #### [NEW] `tools/generate_aruco_pdf.py`
    * Menghasilkan PDF A4/A3 siap cetak (*actual size* 100%) berisi seluruh ID `DICT_4X4_50` (`0`, `1–4`, `10–18`, `49`) ukuran 8×8 cm atau 10×10 cm + *quiet zone* putih 1,5 cm + garis potong + label kecil di luar *quiet zone*.
  * #### [NEW] `tools/calibrate_line.py`
    * Kalibrasi interaktif 1 warna garis (mendukung `DARK_GRAYSCALE` dan `HSV_SINGLE_COLOR`) + preview ROI lantai & hasil deteksi ArUco langsung ke `config/vision_params.yaml`.
  * #### [NEW] `src/myagv_line_vision/src/line_vision_node.cpp`
    * Membuka USB Webcam melalui parameter `camera_device_path` (`/dev/video_line_cam` atau `/dev/v4l/by-id/...`) format `MJPG` `320x240 @ 15–20 FPS` (konfigurabel di YAML).
    * Pipeline 1 Warna Garis: ROI lantai → `DARK_GRAYSCALE` (*GaussianBlur* + *AdaptiveThreshold* / Otsu + morfologi) atau `HSV_SINGLE_COLOR` → kontur valid → `Moments` → `error_x` (`-1.0..1.0`).
    * Pipeline ArUco: `cv::aruco::DICT_4X4_50` (adaptif terhadap versi OpenCV Pi 4) + *debouncing* $\ge 2\text{--}3$ frame konsekutif untuk `aruco_id`, plus ekstraksi `aruco_center_x/y` dan `aruco_yaw_deg`.
    * Mempublikasikan `/agv/line_vision` (`LineVision.msg`).
  * #### [NEW] `src/myagv_line_vision/config/vision_params.yaml`
  * #### [NEW] `src/myagv_line_vision/test/test_line_aruco_detector.cpp`
* **Exit Gate:** `line_vision_node` berjalan stabil di $\ge 15\text{ FPS}$ pada Pi 4 dengan CPU node `< 20%`, membaca garis dan seluruh ID ArUco (`0`, `1–4`, `10–18`) di kondisi terang & mendung tanpa salah ID.

---

### Fase 1.3 — Peta Graf 2×2 Vertikal (Dijkstra) & Uji `LANE_FOLLOWING` + `INTERSECTION_TURN`
* **Tujuan:** Membuat robot mampu berjalan lurus stabil (`< 3 cm` simpangan), menghitung rute tercepat otomatis, dan berbelok $90^\circ$ di persimpangan tanpa *corner cutting*.
* **File yang Dibuat:**
  * #### [NEW] `src/myagv_mission_fsm/config/map_2x2.yaml`
    * Definisi graf **2×2 vertikal** (`ID 0`, `1–4`, `10–18`, `49`), tetangga per arah kompas (`NORTH/EAST/SOUTH/WEST`), jarak segmen aktual (meter), dan penalti belok $90^\circ$.
  * #### [NEW] `src/myagv_mission_fsm/config/fsm_params.yaml`
    * Parameter PID (`Kp/Ki/Kd` untuk `vy` dan `wz`), `vx_cruise`, `critical_error_x_threshold`, `line_lost_timeout_sec: 1.0`, `turn_offset_sec`, `turn_blind_sec`, `turn_timeout_sec`, `aruco_id_cooldown_sec`, dan `control_mode` (`STANDALONE` | `MQTT_CONTROLLED`).
  * #### [NEW] `src/myagv_mission_fsm/myagv_mission_fsm/graph_router.py`
    * Implementasi **Dijkstra Shortest-Path** berbasis state `(node_id, heading)` agar penalti belok $90^\circ$ dan putar balik dihitung akurat; menghasilkan urutan aksi (`STRAIGHT`, `TURN_LEFT_90`, `TURN_RIGHT_90`, `UTURN_180`) + mendukung *auto re-route* jika robot membaca ID di luar rencana.
  * #### [NEW] `src/myagv_mission_fsm/myagv_mission_fsm/mission_fsm_node.py`
    * Mengimplementasikan seluruh state FSM (`IDLE`, `LANE_FOLLOWING`, `PAUSED`, `INTERSECTION_TURN`, `STOP_AND_INSPECT`, `EMERGENCY_STOP`) dengan *state-aware watchdog* (timeout garis 1.0 s hanya pada `LANE_FOLLOWING`; *turn timeout* khusus saat `INTERSECTION_TURN`).
  * #### [NEW] `src/myagv_mission_fsm/test/test_graph_router.py` & `test_fsm_transitions.py`
* **Exit Gate:** Simpangan lateral roda `< 3 cm` dari garis tengah; belok $90^\circ$ di `ID 10–18` bersih tanpa memotong sudut; uji rute tercepat langsung ke Tray 2 memilih jalur optimal; *Emergency Stop* aktif saat simpangan kritis / garis hilang $> 1.0\text{ s}$.

---

### Fase 1.4 — Integrasi `STOP_AND_INSPECT` (`ID 1–4`) & Uji Misi Penuh Tahap 1 (*Standalone*)
* **Tujuan:** Menyelesaikan seluruh Kriteria Lulus PRD Tahap 1 sebelum menyentuh jaringan MQTT.
* **File yang Dibuat:**
  * #### [NEW] `src/myagv_bringup/launch/stage1_standalone.launch.py`
    * Menjalankan `motor_bridge_node`, `line_vision_node`, `mission_fsm_node` (`control_mode: STANDALONE`), dan `front_camera_node` (terisolasi).
* **Aktivitas & Uji:**
  * Integrasi berhenti presisi pada `ID 1–4` (menggunakan `aruco_center_y` agar posisi berhenti konsisten di titik target) + jeda inspeksi *standalone* + *per-ID cooldown* saat keluar dari marker.
  * Uji 1 siklus penuh (`Home 0 → Petak 1 → 2 → 3 → 4 → Home 0`) dan uji rute langsung (`Home 0 → Tray 2`).
* **Exit Gate:** 1 siklus 4 petak berjalan otonom penuh tanpa salah hitung petak, tanpa keluar jalur, total CPU Pi 4 `< 70%`, dan suhu stabil tanpa *thermal throttling*.

---

### Fase 2.1 — Konfigurasi Ethernet `eth0`, Broker Mosquitto & Kerangka `mqtt_bridge_node`
* **Tujuan:** Membangun jalur komunikasi Ethernet LAN kabel yang stabil, non-blocking, dan punya deteksi *online/offline* otomatis.
* **File yang Dibuat:**
  * #### [NEW] `src/myagv_mqtt_bridge/config/mqtt_params.yaml`
    * Konfigurasi `broker_host` (IP statis `eth0` Jetson Nano), `broker_port: 1883`, `robot_id: myagv_01`, `topic_prefix: screenhouse/agv`, keepalive `10 s`, heartbeat `2.0 s`, `disconnect_timeout_sec: 5.0`, `disconnect_policy: SAFE_STOP`, `inspect_timeout_sec: 60`, `auto_resume_on_timeout: false`, dan *exponential backoff* (`1s → 2s → 4s → maks 15s`).
  * #### [NEW] `src/myagv_mqtt_bridge/myagv_mqtt_bridge/mqtt_bridge_node.py`
    * Client `paho-mqtt` non-blocking (`loop_start()`), LWT pada `status/online` (`OFFLINE`), publikasi `ONLINE` saat terhubung, dan *heartbeat* berkala 2.0 detik (CPU %, suhu Pi 4 dari `/sys/class/thermal/thermal_zone0/temp`, `vision_fps`, `line_error_x`, `last_aruco_id`).
  * #### [NEW] `tools/setup_jetson_mosquitto.md` (panduan konfigurasi cepat IP statis `eth0` + Mosquitto LAN di sisi Jetson Nano)
* **Exit Gate:** Jetson menerima `ONLINE` & `heartbeat` stabil tiap 2 detik (CPU `mqtt_bridge_node < 5%`); mencabut kabel `eth0` atau mematikan node memicu `OFFLINE` via LWT dan otomatis *reconnect* saat tersambung kembali.

---

### Fase 2.2 — Kontrak JSON, Validasi Keamanan, Deduplikasi & Prioritas E-Stop
* **Tujuan:** Menjamin seluruh kontrak topik `cmd/*`, `status/*`, dan `event/arrived` aman terhadap payload korup, pesan *retained*, duplikasi QoS 1, dan memiliki latensi E-Stop `< 100 ms`.
* **File yang Dibuat / Diperbarui:**
  * #### [NEW] `src/myagv_mqtt_bridge/myagv_mqtt_bridge/protocol_validator.py`
    * Validasi skema ketat untuk `cmd/mission`, `cmd/inspect`, dan `cmd/estop`; LRU cache 100 `msg_id` terakhir (`IGNORED_DUPLICATE`); penolakan wajib untuk `msg.retain == True` pada `cmd/*`.
  * #### [MODIFY] `src/myagv_mqtt_bridge/myagv_mqtt_bridge/mqtt_bridge_node.py`
    * Menghubungkan callback MQTT ke topik internal `/agv/mission_cmd`, `/agv/inspect_cmd`, `/agv/estop_cmd`, serta meneruskan `/agv/fsm_status` dan `/agv/arrived_event` ke `status/state`, `status/ack`, dan `event/arrived`.
  * #### [NEW] `src/myagv_mqtt_bridge/test/test_mqtt_contract.py`
  * #### [NEW] `tools/mock_jetson_mqtt.py` (CLI penguji dari sisi Jetson/broker untuk mengetes seluruh perintah, `ACK/NACK`, dan mengukur latensi E-Stop).
* **Exit Gate:** 100% unit/integration test kontrak lulus; payload rusak tidak menyebabkan crash; perintah *retained* ditolak; latensi `cmd/estop` → `(0, 0, 0)` di motor `< 100 ms`.

---

### Fase 2.3 — Integrasi End-to-End 4 Petak & Uji Skenario Gangguan
* **Tujuan:** Validasi final operasi penuh Jetson Nano ↔ myAGV 2023 di dalam *screenhouse*.
* **File yang Dibuat:**
  * #### [NEW] `src/myagv_bringup/launch/stage2_full_mqtt.launch.py`
    * Menjalankan seluruh stack Tahap 1 + `mqtt_bridge_node` dengan `control_mode: MQTT_CONTROLLED`.
* **Skenario Uji Wajib:**
  1. **Patroli Penuh (`START_PATROL`):** Jetson kirim `START_PATROL` → 4× handshake (`event/arrived` dengan `aruco_id` mutlak `1..4` → `cmd/inspect: INSPECT_DONE`) → kembali ke `IDLE`.
  2. **Rute Tercepat (`GOTO_PLOTS: [2]`):** Robot dari Home langsung menempuh rute tercepat Dijkstra ke Tray 2 dan berhenti presisi di `ID 2`.
  3. **Fault Injection:**
     * Kirim `INSPECT_DONE` dengan `plot_id` salah → harus ditolak (`REJECTED`) dan robot tetap diam.
     * Simulasi `INSPECT_WAIT_TIMEOUT` → robot tetap terkunci diam (`auto_resume_on_timeout: false`) dan lapor `error_code = INSPECT_WAIT_TIMEOUT`.
     * Cabut kabel Ethernet `eth0` saat robot berjalan → dalam `5.0 s` robot masuk `EMERGENCY_STOP` (`MQTT_DISCONNECTED_STOP`).
* **Exit Gate:** Seluruh skenario normal & gangguan lulus 100%, tanpa gerakan tanpa izin, total CPU Pi 4 `< 70%`.

---

## Verification Plan

### Automated Tests
Dijalankan sebelum deployment lapangan (di lingkungan build ROS 2 / Raspberry Pi 4):
1. **Build & Test C++ + Python via Colcon:**
   ```bash
   colcon build --symlink-install
   colcon test --packages-select myagv_motor_bridge myagv_line_vision myagv_mission_fsm myagv_mqtt_bridge
   colcon test-result --verbose
   ```
2. **Unit Test Python Cepat (Router, FSM, Kontrak MQTT):**
   ```bash
   pytest src/myagv_mission_fsm/test/ src/myagv_mqtt_bridge/test/ -v
   ```
   * Memverifikasi Dijkstra pada peta 2×2 vertikal (termasuk rute langsung ke Tray 2, penalti belok, dan *auto re-route*).
   * Memverifikasi seluruh matriks transisi state FSM (termasuk prioritas E-Stop dan *plot_id mismatch*).
   * Memverifikasi validator JSON MQTT (payload korup, `msg.retain == True`, deduplikasi 100 `msg_id`).
3. **Unit Test C++ (GTest):**
   * `test_protocol_6byte`: verifikasi format 6-byte, batas `vx_max`, checksum, dan trigger *watchdog* 500 ms.
   * `test_line_aruco_detector`: uji citra sintetis garis + marker `DICT_4X4_50` + *debouncing* konsekutif.

### Manual & Hardware-in-the-Loop Verification
1. **Fase 1.1 (Meja — Roda Terangkat):** Pastikan keempat roda Mecanum tidak menyentuh lantai saat uji pertama `motor_bridge_node`; cek kipas `GPIO21` tetap menyala normal dan tidak tersentuh kode.
2. **Fase 1.2 (Cetak HVS → Vinyl Doff):** Cetak dulu beberapa ID ArUco (`0`, `1`, `14`) di kertas HVS biasa untuk verifikasi ukuran piksel ($\ge 35\times 35$ px) & FPS ($\ge 15$ FPS) sebelum cetak massal stiker vinyl matte *opaque*.
3. **Fase 1.3–1.4 (*Screenhouse* — Mode `STANDALONE`):** Ukur simpangan lateral dengan penggaris (`< 3 cm`), verifikasi `htop` (CPU `< 70%`) dan `vcgencmd measure_temp`, serta uji paksa kehilangan garis (`> 1.0 s`) agar `EMERGENCY_STOP` terverifikasi fisik.
4. **Fase 2.1–2.3 (LAN Ethernet `eth0`):** Jalankan `tools/mock_jetson_mqtt.py` (lalu beralih ke aplikasi Jetson Nano asli) untuk mengukur latensi `cmd/estop` (`< 100 ms`) serta menguji cabut kabel `eth0` & *inspect timeout* secara fisik.
