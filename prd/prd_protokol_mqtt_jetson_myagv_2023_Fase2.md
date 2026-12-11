# Product Requirements Document (PRD) — Implementasi Tahap 2
## Protokol Komunikasi MQTT Dua Arah (Jetson Nano ↔ myAGV 2023) untuk Orkestrasi Misi & Sinkronisasi Inspeksi

**Versi Dokumen:** 1.1 (Arsitektur Hybrid C++/Python — Ethernet LAN + 1 Garis & ArUco `DICT_4X4_50`)  
**Target Platform:** Elephant Robotics myAGV 2023 (Raspberry Pi 4) ↔ NVIDIA Jetson Nano (MQTT Broker & Koordinator AI/Inspeksi)  
**Dokumen Induk / Prasyarat:** [PRD Tahap 1 — Sistem Navigasi Hybrid Static-Visual myAGV 2023](./prd_navigasi_myagv_2023_smart_screenhouse_Fase1.md)  
**Tujuan Dokumen:** Menjadi *Single Source of Truth*, kontrak data (*interface contract*), dan batasan ketat (*guardrails*) bagi AI Engineering Agent (Antigravity) untuk membangun integrasi MQTT yang aman, deterministik, ringan, dan terisolasi dari kontrol motor *real-time*.

---

## 1. Latar Belakang & Tujuan Integrasi (Tahap 2)
Setelah **Tahap 1** (navigasi 1 warna garis jalan + **ArUco Marker `DICT_4X4_50`** untuk persimpangan `ID 10–18` dan titik henti mutlak `ID 1–4` secara *standalone*) berjalan stabil, **Tahap 2** menghubungkan **myAGV 2023** dengan **NVIDIA Jetson Nano** melalui protokol **MQTT** menggunakan koneksi **LAN kabel (Ethernet / `eth0`)**.

### Pembagian Peran Komputasi
1. **NVIDIA Jetson Nano (Koordinator & Broker):**
   * Menjalankan **MQTT Broker lokal** (mis. Eclipse Mosquitto) yang terhubung langsung ke myAGV melalui **Ethernet LAN kabel**.
   * Mengirim perintah misi tingkat tinggi (mulai patroli penuh, pilih petak sawah 1–4, jeda/batalkan misi, atau *Emergency Stop*).
   * Menjalankan pemrosesan AI/inspeksi tanaman padi atau kendali aktuator/lengan inspeksi saat myAGV tiba di titik inspeksi **ArUco `ID 1–4`**, lalu mengirim sinyal selesai (`INSPECT_DONE`) agar myAGV melanjutkan perjalanan.
   * Memantau status FSM, lokasi `aruco_id` / petak aktif yang terverifikasi secara mutlak, kesehatan sistem, dan status *online/offline* robot.
2. **myAGV 2023 / Raspberry Pi 4 (Eksekutor Navigasi):**
   * Tetap fokus pada navigasi deterministik ringan (OpenCV C++ 1 garis + ArUco `DICT_4X4_50` + PID + FSM) sesuai PRD Tahap 1.
   * Menambahkan satu node modular baru (`mqtt_bridge_node`) untuk menerima perintah MQTT, memvalidasi keamanan/state, meneruskannya ke `mission_fsm_node`, serta mempublikasikan event kedatangan, `ACK/NACK`, status FSM, dan *heartbeat* ke Jetson Nano.

---

## 2. ATURAN KERAS & BATASAN AI (HARD CONSTRAINTS FOR ANTIGRAVITY)
AI **WAJIB** mematuhi seluruh aturan berikut tanpa pengecualian:

1. **WARISAN MUTLAK PRD TAHAP 1:** Seluruh batasan perangkat keras PRD Tahap 1 tetap berlaku penuh:
   * **DILARANG MENYENTUH `GPIO21`** (termasuk larangan `GPIO.cleanup()` global).
   * Kamera CSI `ov5647` wajib via `camera_ros`; USB Webcam wajib via `/dev/v4l/by-id/...` atau *udev symlink*.
   * Protokol serial 6-byte pada `/dev/ttyAMA2` tidak boleh diubah.
   * Total beban CPU Raspberry Pi 4 tetap dijaga **di bawah 70%**.
2. **ISOLASI DARI KONTROL MOTOR LANGSUNG:** `mqtt_bridge_node` **DILARANG** membuka port serial `/dev/ttyAMA2` dan **DILARANG** mempublikasikan perintah gerak kontinu (`/cmd_vel` teleop) dari MQTT. Seluruh perintah navigasi wajib masuk melalui antarmuka `mission_fsm_node`.
3. **NON-BLOCKING & AUTO-RECONNECT:** Client MQTT wajib berjalan secara non-blocking (mis. `paho-mqtt` `loop_start()` pada thread terpisah) sehingga gangguan tautan Ethernet (kabel longgar/*link down*) atau *restart* Broker **tidak pernah** membekukan loop kontrol PID/FSM atau memicu keterlambatan *watchdog*. Reconnect wajib menggunakan *exponential backoff*.
4. **ABAIKAN PERINTAH *RETAINED*:** Semua topik perintah (`cmd/*`) wajib dipublikasikan dengan `retain=false`. Selain itu, `mqtt_bridge_node` **WAJIB menolak/mengabaikan** pesan apa pun di topik `cmd/*` yang memiliki flag `msg.retain == True` untuk mencegah robot tiba-tiba bergerak sendiri saat *booting* atau *reconnect*.
5. **VALIDASI SKEMA & IDEMPOTENCY WAJIB:** Setiap payload JSON yang masuk wajib divalidasi (struktur JSON, enum perintah, rentang `plot_id` `1..4`, keberadaan `msg_id`). Payload korup/invalid wajib dibalas `REJECTED` tanpa menyebabkan *exception/crash*. Pesan duplikat dengan `msg_id` yang sama (akibat pengiriman ulang QoS 1) wajib diabaikan secara idempoten (`IGNORED_DUPLICATE`).
6. **ZERO MEDIA STREAMING VIA MQTT:** **DILARANG** mengirim *frame* video, stream kamera, atau gambar berukuran besar secara berkala melalui MQTT agar antrean broker, memori, dan CPU Raspberry Pi 4 tidak tersaturasi (meskipun terhubung via Ethernet LAN kabel). MQTT hanya untuk sinyal kontrol, event, dan telemetri JSON ringan.
7. **KONFIGURASI EKSTERNAL:** Alamat IP broker, port, kredensial autentikasi (jika aktif), `robot_id`, QoS, dan parameter *timeout* wajib diletakkan di `config/mqtt_params.yaml` (dilarang *hardcode* di dalam kode sumber).

---

## 3. Topologi Jaringan & Spesifikasi Broker

Komunikasi antara NVIDIA Jetson Nano dan Raspberry Pi 4 (myAGV 2023) menggunakan **LAN kabel (Ethernet / `eth0`)** — baik *direct Ethernet link* maupun melalui *switch* LAN — dengan **IP statis** agar deterministik, berlatensi rendah, dan tidak bergantung pada Wi-Fi/DHCP.

| Komponen | Alamat / Identitas | Peran & Konfigurasi | Catatan |
| :--- | :--- | :--- | :--- |
| **Media Fisik Jaringan** | Ethernet LAN Kabel (`eth0`) | Koneksi langsung (*point-to-point*) atau *switch* LAN | Gunakan subnet statis khusus Ethernet agar tidak bentrok dengan `wlan0` (`192.168.100.109` jika Wi-Fi masih dipakai untuk SSH *debugging*) |
| **MQTT Broker (Jetson Nano)** | `[TBD: IP Statis eth0 Jetson Nano]` Port `1883` | Broker lokal (Mosquitto) di interface Ethernet LAN | Opsional autentikasi `username/password` & TLS `8883` |
| **MQTT Client (myAGV 2023)** | `[TBD: IP Statis eth0 Pi 4]` (`client_id: myagv_01`) | Node `mqtt_bridge_node` (`paho-mqtt`, MQTT v3.1.1 / v5) | `clean_session: true`, **LWT aktif** |
| **Keep-Alive & Heartbeat** | MQTT Keep-Alive `10 s` / Heartbeat `2.0 s` | Deteksi putus tautan Ethernet/broker & status kesehatan robot | LWT otomatis memicu status `OFFLINE` di broker |

---

## 4. Skema Topik MQTT (Namespace Terstruktur)
Prefix standar: `screenhouse/agv/<robot_id>/` (default `<robot_id>` = `myagv_01`, dapat diatur di `config/mqtt_params.yaml`).

### 4.1 Arah Jetson Nano → myAGV 2023 (Di-*subscribe* oleh myAGV)

| Topik | QoS | Retain | Fungsi |
| :--- | :---: | :---: | :--- |
| `screenhouse/agv/myagv_01/cmd/mission` | `1` | `false` | Memulai misi patroli penuh (`1→2→3→4`), menuju daftar petak tertentu, jeda (`PAUSE`), lanjut (`RESUME`), atau membatalkan misi (`CANCEL_MISSION`). |
| `screenhouse/agv/myagv_01/cmd/inspect` | `1` | `false` | Sinkronisasi saat robot berada di `STOP_AND_INSPECT`: `INSPECT_DONE` (lanjut ke petak berikut), `INSPECT_EXTEND` (perpanjang waktu tunggu), atau `INSPECT_ABORT`. |
| `screenhouse/agv/myagv_01/cmd/estop` | `1` | `false` | Perintah darurat prioritas tertinggi: `STOP` (kunci roda segera) dan `RESET` (kembalikan dari `EMERGENCY_STOP` ke `IDLE` setelah aman). |

### 4.2 Arah myAGV 2023 → Jetson Nano (Di-*publish* oleh myAGV)

| Topik | QoS | Retain | Fungsi |
| :--- | :---: | :---: | :--- |
| `screenhouse/agv/myagv_01/status/online` | `1` | `true` | Status konektivitas (`ONLINE` saat terkoneksi; otomatis berubah menjadi `OFFLINE` via **Last Will and Testament / LWT** jika koneksi terputus mendadak). |
| `screenhouse/agv/myagv_01/status/state` | `1` | `true` | Dipublikasikan setiap kali terjadi perubahan state FSM, perubahan petak aktif, atau perubahan status misi. |
| `screenhouse/agv/myagv_01/event/arrived` | `1` | `false` | Event pemicu saat myAGV berhenti presisi di marker ArUco Petak 1–4 (`ID 1..4`, state `STOP_AND_INSPECT`) agar Jetson Nano memulai proses inspeksi/AI/lengan robot dengan identitas petak mutlak. |
| `screenhouse/agv/myagv_01/status/ack` | `1` | `false` | Konfirmasi atas setiap perintah masuk (`ACCEPTED`, `REJECTED`, `IGNORED_DUPLICATE`) dengan referensi `ref_msg_id`. |
| `screenhouse/agv/myagv_01/status/heartbeat` | `0` | `false` | Telemetri berkala (setiap 2.0 detik) berisi state FSM, beban CPU, suhu Pi 4, FPS visi garis, dan status deteksi garis. |

---

## 5. Kontrak Payload JSON

Seluruh payload menggunakan UTF-8 JSON. Setiap pesan perintah dan event **wajib** menyertakan `schema_version`, `msg_id` (unik, mis. UUIDv4 atau `<source>-<epoch_ms>-<seq>`), dan `timestamp` (ISO-8601 UTC atau *epoch* milidetik).

### 5.1 Perintah Misi (`cmd/mission`)
```json
{
  "schema_version": "1.0",
  "msg_id": "jetson-20261124-0001",
  "timestamp": 1795513200000,
  "mission_id": "patrol-20261124-01",
  "action": "START_PATROL",
  "plots": [1, 2, 3, 4],
  "inspect_timeout_sec": 60
}
```
* Nilai `action` yang valid:
  * `START_PATROL`: Menjalankan urutan standar 4 petak (`[1, 2, 3, 4]`).
  * `GOTO_PLOTS`: Menuju urutan petak/tray spesifik pada array `plots` (elemen integer valid `1..4`, tidak kosong) menggunakan perhitungan rute tercepat otomatis (**Dijkstra**) pada peta 2x2 vertikal `config/map_2x2.yaml`.
  * `PAUSE`: Menahan posisi dengan aman (hanya saat `LANE_FOLLOWING`, berhenti di atas garis jalur utama).
  * `RESUME`: Melanjutkan misi yang di-`PAUSE`.
  * `CANCEL_MISSION`: Membatalkan misi aktif dan berhenti dengan aman (kembali ke `IDLE`).

### 5.2 Perintah Sinkronisasi Inspeksi (`cmd/inspect`)
```json
{
  "schema_version": "1.0",
  "msg_id": "jetson-20261124-0002",
  "timestamp": 1795513245000,
  "mission_id": "patrol-20261124-01",
  "plot_id": 1,
  "action": "INSPECT_DONE",
  "extend_sec": 0
}
```
* Nilai `action` yang valid:
  * `INSPECT_DONE`: Inspeksi pada `plot_id` selesai; myAGV bergerak melewati marker ArUco petak (`ID 1..4`) dengan *cooldown* per-ID dan melanjutkan misi.
  * `INSPECT_EXTEND`: Memperpanjang *watchdog timer* inspeksi sebesar `extend_sec` (maksimal sesuai batas YAML).
  * `INSPECT_ABORT`: Membatalkan inspeksi dan menghentikan misi (`IDLE` atau `EMERGENCY_STOP` sesuai konfigurasi aman).
* **Aturan Validasi Ketat:** `plot_id` dan `mission_id` **wajib cocok** dengan petak & misi yang sedang aktif di `STOP_AND_INSPECT`. Jika tidak cocok, perintah **ditolak (`REJECTED`)** untuk mencegah sinyal terlambat menggerakkan robot di petak yang salah.

### 5.3 Perintah Emergency Stop (`cmd/estop`)
```json
{
  "schema_version": "1.0",
  "msg_id": "jetson-20261124-0099",
  "timestamp": 1795513250000,
  "action": "STOP",
  "reason": "operator_manual_override"
}
```
* Nilai `action` yang valid:
  * `STOP`: Memaksa `mission_fsm_node` segera masuk `EMERGENCY_STOP` (`vx=0, vy=0, wz=0`) dari state apa pun.
  * `RESET`: Mengizinkan transisi dari `EMERGENCY_STOP` → `IDLE` (robot **tidak** langsung bergerak; tetap diam menunggu perintah `cmd/mission` baru).

### 5.4 Event Kedatangan di Petak (`event/arrived`)
```json
{
  "schema_version": "1.0",
  "msg_id": "agv-20261124-0010",
  "timestamp": 1795513230000,
  "mission_id": "patrol-20261124-01",
  "event": "ARRIVED_AT_PLOT",
  "plot_id": 1,
  "aruco_id": 1,
  "fsm_state": "STOP_AND_INSPECT",
  "ready_for_inspection": true
}
```

### 5.5 Status FSM (`status/state`)
```json
{
  "schema_version": "1.0",
  "timestamp": 1795513230100,
  "fsm_state": "STOP_AND_INSPECT",
  "mission_id": "patrol-20261124-01",
  "mission_status": "RUNNING",
  "current_plot": 1,
  "remaining_plots": [2, 3, 4],
  "last_aruco_id": 1,
  "last_marker_type": "PLOT_STOP",
  "error_code": "NONE"
}
```
* Nilai `error_code` standar: `NONE`, `LINE_DEVIATION_CRITICAL`, `LINE_LOST_TIMEOUT`, `HARD_STOP_MARKER`, `TURN_TIMEOUT`, `OBSTACLE_STOP`, `INSPECT_WAIT_TIMEOUT`, `MQTT_DISCONNECTED_STOP`, `REMOTE_ESTOP`, `MOTOR_WATCHDOG_FAULT`.

### 5.6 Konfirmasi Perintah (`status/ack`)
```json
{
  "schema_version": "1.0",
  "timestamp": 1795513200050,
  "ref_msg_id": "jetson-20261124-0001",
  "topic": "cmd/mission",
  "status": "ACCEPTED",
  "reason": "mission_started",
  "fsm_state": "LANE_FOLLOWING"
}
```
* Nilai `status`: `ACCEPTED`, `REJECTED`, `IGNORED_DUPLICATE`.

### 5.7 Telemetri Heartbeat (`status/heartbeat`) & LWT (`status/online`)
* **`status/online` (Retained):**
  * Saat terhubung: `{"status": "ONLINE", "robot_id": "myagv_01", "timestamp": 1795513190000}`
  * LWT saat terputus mendadak: `{"status": "OFFLINE", "robot_id": "myagv_01", "reason": "lwt_unexpected_disconnect"}`
* **`status/heartbeat` (setiap 2.0 detik):**
```json
{
  "schema_version": "1.0",
  "timestamp": 1795513232000,
  "uptime_sec": 412,
  "fsm_state": "STOP_AND_INSPECT",
  "cpu_percent": 34.5,
  "cpu_temp_c": 52.1,
  "vision_fps": 18.4,
  "line_detected": true,
  "line_error_x": 0.02,
  "last_aruco_id": 1
}
```

---

## 6. Arsitektur Perangkat Lunak & Integrasi dengan FSM (Tahap 1)

### 6.1 Pemetaan Node Tambahan (Arsitektur Hybrid C++ / Python)
Menambahkan 1 node baru tanpa merusak kemampuan operasi *standalone* Tahap 1 (melengkapi node C++ `motor_bridge_node` & `line_vision_node` serta node Python `mission_fsm_node` dari PRD Tahap 1):
* **`mqtt_bridge_node` (Python / `rclpy` + `paho-mqtt`):**
  * Menangani koneksi MQTT ke broker Jetson Nano, validasi JSON, deduplikasi `msg_id` (cache LRU 100 ID terakhir), penolakan pesan *retained* pada `cmd/*`, dan publikasi telemetri/event.
  * Berkomunikasi dengan `mission_fsm_node` melalui topik/service ROS internal (mis. `/agv/mission_cmd`, `/agv/inspect_cmd`, `/agv/estop_cmd`, `/agv/fsm_status`, `/agv/arrived_event`), sehingga `mission_fsm_node` tetap dapat diuji lokal tanpa memerlukan broker MQTT.

### 6.2 Alur Handshake Misi & Sinkronisasi Inspeksi

```mermaid
sequenceDiagram
    participant J as Jetson Nano (Broker & AI)
    participant B as mqtt_bridge_node (Pi 4)
    participant F as mission_fsm_node (Pi 4)

    J->>B: cmd/mission (START_PATROL, plots=[1,2,3,4])
    B->>F: Teruskan perintah misi (validasi state == IDLE)
    F-->>B: Accepted -> state=LANE_FOLLOWING
    B-->>J: status/ack (ACCEPTED) & status/state (LANE_FOLLOWING)

    Note over F: Menyusuri 1 garis jalur utama & berbelok sesuai ArUco persimpangan (ID 10-18)
    Note over F: Membaca ArUco ID 1 (Petak 1) -> berhenti penuh (0,0,0)

    F-->>B: Event ARRIVED_AT_PLOT (plot_id=1, aruco_id=1) -> state=STOP_AND_INSPECT
    B-->>J: event/arrived (plot_id=1, aruco_id=1, ready_for_inspection=true)
    B-->>J: status/state (STOP_AND_INSPECT, current_plot=1, last_aruco_id=1)

    Note over J: Jetson menjalankan AI / inspeksi / lengan robot di Petak 1

    J->>B: cmd/inspect (INSPECT_DONE, plot_id=1)
    B->>F: Validasi state==STOP_AND_INSPECT & plot_id==1
    F-->>B: Accepted -> lewati ArUco ID 1 (cooldown) -> state=LANE_FOLLOWING
    B-->>J: status/ack (ACCEPTED) & status/state (LANE_FOLLOWING)

    Note over J,F: Siklus berulang untuk Petak 2, 3, dan 4 hingga misi selesai -> state=IDLE
```

### 6.3 Matriks Validasi State FSM

| Perintah Masuk | State Diizinkan | Perilaku Jika Valid | Perilaku Jika Tidak Valid |
| :--- | :--- | :--- | :--- |
| `START_PATROL` / `GOTO_PLOTS` | `IDLE` | Mulai misi → `LANE_FOLLOWING` + `ACCEPTED` | Tolak (`REJECTED`, alasan `robot_busy` atau `in_estop`) |
| `PAUSE` | `LANE_FOLLOWING` | Berhenti aman di garis + `ACCEPTED` | Tolak (`REJECTED`) |
| `RESUME` | `PAUSED` | Lanjutkan `LANE_FOLLOWING` + `ACCEPTED` | Tolak (`REJECTED`) |
| `CANCEL_MISSION` | `LANE_FOLLOWING`, `PAUSED`, `STOP_AND_INSPECT` | Hentikan motor & hapus antrean → `IDLE` + `ACCEPTED` | Tolak (`REJECTED`) |
| `INSPECT_DONE` / `INSPECT_EXTEND` | `STOP_AND_INSPECT` (dan `plot_id` & `mission_id` cocok) | Lewati ArUco petak → `LANE_FOLLOWING` / tambah timer + `ACCEPTED` | Tolak (`REJECTED`, alasan `invalid_state_or_plot_mismatch`) |
| `estop: STOP` | **SEMUA STATE** | Langsung kunci motor → `EMERGENCY_STOP` + `ACCEPTED` | — (selalu diproses prioritas tertinggi) |
| `estop: RESET` | `EMERGENCY_STOP` | Bersihkan status darurat → `IDLE` (diam) + `ACCEPTED` | Tolak (`REJECTED`) |

---

## 7. Mekanisme Keamanan, Fail-Safe & Penanganan Edge Cases

1. **Tautan Ethernet LAN / Broker Terputus Saat Misi Berjalan:**
   * Jika koneksi MQTT terputus (mis. kabel Ethernet longgar/*link down* atau proses Mosquitto mati) melebihi `disconnect_timeout_sec` (default `5.0` detik) saat robot sedang bergerak (`LANE_FOLLOWING` / `INTERSECTION_TURN`):
     * Kebijakan default (`disconnect_policy: SAFE_STOP`): robot segera masuk `EMERGENCY_STOP` dengan `error_code = MQTT_DISCONNECTED_STOP` agar tidak beroperasi tanpa pengawasan di jalur tanpa sekat.
     * Opsi konfigurasi (`FINISH_TO_NEXT_STOP`): dapat dipilih di YAML jika diinginkan robot berhenti di marker ArUco petak (`ID 1..4`) berikutnya lalu menunggu *reconnect*.
2. **Timeout Menunggu `INSPECT_DONE` dari Jetson Nano:**
   * Selama berada di `STOP_AND_INSPECT`, apabila Jetson Nano tidak mengirim `INSPECT_DONE` melebihi `inspect_timeout_sec` (default `60` detik):
     * **Default aman (`auto_resume_on_timeout: false`):** Robot **tetap terkunci diam** (`0, 0, 0`) dan menerbitkan `status/state` dengan `error_code = INSPECT_WAIT_TIMEOUT`. Ini mencegah robot melaju saat lengan/peralatan inspeksi masih aktif atau belum ditarik kembali.
     * Robot baru bergerak kembali setelah menerima `INSPECT_DONE`, `CANCEL_MISSION`, atau `estop: RESET`.
3. **Mode Fallback Tahap 1 (Offline / Standalone):**
   * `mission_fsm_node` menyediakan parameter `control_mode` (`STANDALONE` vs `MQTT_CONTROLLED`) di YAML. Saat mode `STANDALONE`, Tahap 1 tetap bisa diuji langsung tanpa Jetson Nano maupun broker MQTT.
4. **Penanganan *Duplicate Delivery* (QoS 1):**
   * Karena QoS 1 menjamin *at-least-once*, `mqtt_bridge_node` menyimpan cache 100 `msg_id` terakhir. Jika `msg_id` yang sama tiba kembali, perintah tidak dieksekusi ulang dan dibalas `IGNORED_DUPLICATE`.

---

## 8. Persyaratan Non-Fungsional & Budget Resource
* **Overhead CPU `mqtt_bridge_node`:** Maksimal **< 5%** CPU pada Raspberry Pi 4 (total seluruh node Tahap 1 + Tahap 2 tetap **< 70%**).
* **Latensi *Emergency Stop*:** Waktu dari `cmd/estop` diterima broker hingga perintah `(0, 0, 0)` dikirim ke motor **< 100 ms** pada koneksi Ethernet LAN kabel.
* **Stabilitas Reconnect:** Mampu pulih otomatis ketika broker Mosquitto di Jetson Nano di-restart atau tautan Ethernet sempat terputus (*link down*) sementara, dengan *exponential backoff* (`1s → 2s → 4s → maks 15s`) tanpa *memory leak* atau *zombie thread*.
* **Konfigurasi Tanpa Ubah Kode:** Seluruh parameter koneksi, topik prefix, timeout, dan kebijakan *fail-safe* wajib tersimpan di `config/mqtt_params.yaml`.

---

## 9. Tahapan Implementasi & Kriteria Penerimaan (Milestones Tahap 2)

### Fase 2.1: Setup Broker Jetson Nano & Uji Konektivitas Ethernet LAN
* **Tugas:** Konfigurasi IP statis `eth0` pada Jetson Nano & Raspberry Pi 4, setup Mosquitto di Jetson Nano (opsi auth), implementasi kerangka `mqtt_bridge_node` di Raspberry Pi 4 dengan `config/mqtt_params.yaml`, LWT `status/online`, dan publikasi `status/heartbeat`.
* **Kriteria Lulus:** Jetson menerima `ONLINE` saat node aktif, `heartbeat` stabil tiap 2 detik (CPU node < 5%), dan status otomatis berubah ke `OFFLINE` via LWT saat proses dihentikan mendadak atau kabel Ethernet dicabut.

### Fase 2.2: Implementasi Kontrak JSON, Validasi & Emergency Stop
* **Tugas:** Menghubungkan `mqtt_bridge_node` ke `mission_fsm_node` via topik/service ROS internal, menerapkan validasi skema, penolakan pesan *retained*, deduplikasi `msg_id`, `ACK/NACK`, dan jalur prioritas `cmd/estop`.
* **Kriteria Lulus:** Semua perintah valid/invalid teruji otomatis (unit/integration test); payload rusak tidak membuat node crash; perintah *retained* diabaikan; latensi `cmd/estop` → motor berhenti `< 100 ms`.

### Fase 2.3: Uji Handshake End-to-End 4 Petak Sawah
* **Tugas:** Menjalankan siklus penuh dari Jetson Nano (`START_PATROL` → myAGV tiba di Petak 1–4 → kirim `event/arrived` → tunggu `INSPECT_DONE` dari Jetson → lanjut hingga selesai), serta uji skenario gangguan (kabel Ethernet dicabut/broker restart, `plot_id` salah, dan *inspect timeout*).
* **Kriteria Lulus:** 1 siklus penuh 4 petak berjalan sinkron tanpa *race condition*, tidak ada gerakan tanpa izin saat *timeout*, dan total CPU Raspberry Pi 4 tetap di bawah 70%.

---

## 10. Hal di Luar Ruang Lingkup (Out of Scope)
* Kontrol manual kecepatan roda secara langsung (`vx/vy/wz` teleop/joystick) melalui MQTT.
* Pengiriman stream video atau file gambar mentah kamera CSI/USB melalui payload MQTT.
* Implementasi model AI, klasifikasi penyakit padi, atau driver lengan robot di sisi Jetson Nano (dokumen ini hanya menetapkan kontrak protokol MQTT dan implementasi di sisi myAGV 2023).
* Koneksi broker cloud publik di luar jaringan LAN *Smart Screenhouse*.
