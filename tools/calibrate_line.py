#!/usr/bin/env python3
"""
Alat Kalibrasi Interaktif 1 Warna Garis + Uji Baca ArUco DICT_4X4_50
Proyek: myAGV 2023 Smart Screenhouse V.2.0 (Fase 1.2)

Fitur:
- Mendukung mode DARK_GRAYSCALE (lakban hitam doff di lantai semen terang) dan
  HSV_SINGLE_COLOR (1 warna lakban cerah, mis. kuning).
- Live preview ROI lantai, mask biner, centroid error_x, dan deteksi ArUco DICT_4X4_50.
- Tekan 'm' untuk ganti mode (DARK_GRAYSCALE <-> HSV_SINGLE_COLOR).
- Tekan 's' untuk menyimpan hasil kalibrasi ke src/myagv_line_vision/config/vision_params.yaml.
- Tekan 'q' / ESC untuk keluar.

Aturan Keras #3:
- Di Raspberry Pi 4 (Linux), WAJIB pakai path permanen (--device /dev/video_line_cam atau /dev/v4l/by-id/...).
- Untuk uji coba sementara di MacBook, gunakan flag eksplisit --macos-index 0.
"""

import argparse
import os
import platform
import sys
import time

try:
    import cv2
    import numpy as np
except ImportError as exc:
    print(f"[ERROR] OpenCV/NumPy belum terpasang di Python ini: {exc}")
    print("Install terlebih dahulu (contoh di virtualenv/Pi): pip install opencv-contrib-python numpy")
    sys.exit(1)


DEFAULT_YAML_PATH = os.path.abspath(
    os.path.join(
        os.path.dirname(__file__),
        "..",
        "src",
        "myagv_line_vision",
        "config",
        "vision_params.yaml",
    )
)


def create_aruco_detector():
    aruco = cv2.aruco
    aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    if hasattr(aruco, "ArucoDetector"):
        params = aruco.DetectorParameters()
        params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        detector = aruco.ArucoDetector(aruco_dict, params)
        return lambda gray: detector.detectMarkers(gray)
    params = aruco.DetectorParameters_create()
    params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    return lambda gray: aruco.detectMarkers(gray, aruco_dict, parameters=params)


def classify_aruco_id(mid: int) -> str:
    if mid == 0:
        return "HOME_BASE"
    if 1 <= mid <= 4:
        return "PLOT_STOP"
    if 10 <= mid <= 18:
        return "INTERSECTION"
    if mid == 49:
        return "HARD_STOP"
    return "UNKNOWN"


def save_vision_yaml(path: str, cfg: dict) -> None:
    content = f"""line_vision_node:
  ros__parameters:
    # WAJIB path permanen (udev symlink atau /dev/v4l/by-id/...). DILARANG angka indeks seperti "0".
    camera_device_path: "{cfg['camera_device_path']}"
    frame_width: {cfg['frame_width']}
    frame_height: {cfg['frame_height']}
    target_fps: {cfg['target_fps']}
    use_mjpg: true
    publish_topic: "/agv/line_vision"

    # Pilihan mode 1 warna garis: "DARK_GRAYSCALE" atau "HSV_SINGLE_COLOR"
    line_mode: "{cfg['line_mode']}"

    line_roi_y_start: {cfg['line_roi_y_start']:.2f}
    line_roi_y_end: {cfg['line_roi_y_end']:.2f}
    line_roi_x_start: {cfg['line_roi_x_start']:.2f}
    line_roi_x_end: {cfg['line_roi_x_end']:.2f}

    adaptive_block_size: {cfg['adaptive_block_size']}
    adaptive_c: {cfg['adaptive_c']:.1f}
    dark_max_gray: {cfg['dark_max_gray']}

    hsv_h_min: {cfg['hsv_h_min']}
    hsv_h_max: {cfg['hsv_h_max']}
    hsv_s_min: {cfg['hsv_s_min']}
    hsv_s_max: {cfg['hsv_s_max']}
    hsv_v_min: {cfg['hsv_v_min']}
    hsv_v_max: {cfg['hsv_v_max']}

    morph_kernel_size: {cfg['morph_kernel_size']}
    min_line_area_px: {cfg['min_line_area_px']}
    max_line_width_ratio: 0.55

    critical_error_x_threshold: 0.70
    critical_deviation_frames: 3

    mask_aruco_from_line: true
    aruco_mask_padding_ratio: 0.25
    min_aruco_size_px: 24.0
    aruco_debounce_frames: 2

    id_mapping:
      home_id: 0
      plot_id_min: 1
      plot_id_max: 4
      intersection_id_min: 10
      intersection_id_max: 18
      hard_stop_id: 49
"""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(content)
    print(f"[SAVED] Konfigurasi kalibrasi disimpan ke: {path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Kalibrasi 1 Warna Garis & Uji ArUco DICT_4X4_50")
    parser.add_argument("--device", default="/dev/video_line_cam", help="Path permanen kamera USB (Linux/Pi 4)")
    parser.add_argument("--macos-index", type=int, default=None, help="Khusus uji lokal di macOS (mis. 0)")
    parser.add_argument("--width", type=int, default=320)
    parser.add_argument("--height", type=int, default=240)
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--mode", choices=["DARK_GRAYSCALE", "HSV_SINGLE_COLOR"], default="DARK_GRAYSCALE")
    parser.add_argument("--save-path", default=DEFAULT_YAML_PATH)
    args = parser.parse_args()

    if args.macos_index is not None:
        if platform.system() != "Darwin":
            print("[ERROR] --macos-index hanya diperbolehkan di macOS. Di Pi 4 wajib pakai --device /dev/v4l/by-id/...")
            sys.exit(2)
        cap = cv2.VideoCapture(args.macos_index)
        saved_device = "/dev/video_line_cam"
    else:
        if args.device.isdigit():
            print("[ERROR] Dilarang memasukkan indeks angka di --device (Hard Constraint #3). Gunakan /dev/video_line_cam atau /dev/v4l/by-id/...")
            sys.exit(2)
        cap = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
        saved_device = args.device

    if not cap.isOpened():
        print(f"[ERROR] Gagal membuka kamera ({args.macos_index if args.macos_index is not None else args.device})")
        sys.exit(1)

    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, args.fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    detect_aruco = create_aruco_detector()
    mode = args.mode

    win_ctrl = "Kalibrasi Controls"
    cv2.namedWindow(win_ctrl, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win_ctrl, 420, 360)
    cv2.createTrackbar("ROI_Y0 %", win_ctrl, 45, 90, lambda _: None)
    cv2.createTrackbar("ROI_Y1 %", win_ctrl, 95, 100, lambda _: None)
    cv2.createTrackbar("BlockSize", win_ctrl, 101, 151, lambda _: None)
    cv2.createTrackbar("AdaptiveC", win_ctrl, 15, 45, lambda _: None)
    cv2.createTrackbar("DarkMax", win_ctrl, 135, 220, lambda _: None)
    cv2.createTrackbar("H_min", win_ctrl, 18, 179, lambda _: None)
    cv2.createTrackbar("H_max", win_ctrl, 38, 179, lambda _: None)
    cv2.createTrackbar("S_min", win_ctrl, 90, 255, lambda _: None)
    cv2.createTrackbar("V_min", win_ctrl, 90, 255, lambda _: None)
    cv2.createTrackbar("MinArea", win_ctrl, 250, 2000, lambda _: None)

    print("Kontrol Keyboard: [m] ganti mode garis | [s] simpan YAML | [q] keluar")
    prev_t = time.monotonic()
    ema_fps = 0.0

    while True:
        ok, raw_frame = cap.read()
        if not ok or raw_frame is None:
            continue

        # Paksa resize ke resolusi target (mis. 320x240) karena macOS AVFoundation sering mengabaikan CAP_PROP_FRAME_WIDTH
        if raw_frame.shape[1] != args.width or raw_frame.shape[0] != args.height:
            frame = cv2.resize(raw_frame, (args.width, args.height), interpolation=cv2.INTER_AREA)
        else:
            frame = raw_frame

        now = time.monotonic()
        dt = max(1e-4, now - prev_t)
        prev_t = now
        ema_fps = (1.0 / dt) if ema_fps == 0 else (0.85 * ema_fps + 0.15 / dt)

        h, w = frame.shape[:2]
        y0_pct = min(cv2.getTrackbarPos("ROI_Y0 %", win_ctrl), 90)
        y1_pct = max(y0_pct + 5, min(cv2.getTrackbarPos("ROI_Y1 %", win_ctrl), 100))
        y0, y1 = int(h * y0_pct / 100.0), int(h * y1_pct / 100.0)
        x0, x1 = int(w * 0.05), int(w * 0.95)

        block_size = max(3, cv2.getTrackbarPos("BlockSize", win_ctrl))
        if block_size % 2 == 0:
            block_size += 1
        adaptive_c = float(cv2.getTrackbarPos("AdaptiveC", win_ctrl))
        dark_max = cv2.getTrackbarPos("DarkMax", win_ctrl)
        h_min = cv2.getTrackbarPos("H_min", win_ctrl)
        h_max = max(h_min, cv2.getTrackbarPos("H_max", win_ctrl))
        s_min = cv2.getTrackbarPos("S_min", win_ctrl)
        v_min = cv2.getTrackbarPos("V_min", win_ctrl)
        min_area = max(50, cv2.getTrackbarPos("MinArea", win_ctrl))

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detect_aruco(gray)

        roi = frame[y0:y1, x0:x1]
        if mode == "DARK_GRAYSCALE":
            blur = cv2.GaussianBlur(gray[y0:y1, x0:x1], (5, 5), 0)
            mask = cv2.adaptiveThreshold(blur, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, block_size, adaptive_c)
            _, dark_cap = cv2.threshold(blur, dark_max, 255, cv2.THRESH_BINARY_INV)
            mask = cv2.bitwise_and(mask, dark_cap)
        else:
            blur = cv2.GaussianBlur(roi, (5, 5), 0)
            hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, np.array([h_min, s_min, v_min]), np.array([h_max, 255, 255]))

        # Mask ArUco bboxes from line mask
        if ids is not None and len(ids) > 0:
            for c_arr in corners:
                pts = np.asarray(c_arr, dtype=np.float32).reshape(-1, 2).astype(int)
                bx, by, bw, bh = cv2.boundingRect(pts)
                pad_x, pad_y = int(bw * 0.25), int(bh * 0.25)
                rx0 = max(0, bx - pad_x - x0)
                ry0 = max(0, by - pad_y - y0)
                rx1 = min(x1 - x0, bx + bw + pad_x - x0)
                ry1 = min(y1 - y0, by + bh + pad_y - y0)
                if rx1 > rx0 and ry1 > ry0:
                    mask[ry0:ry1, rx0:rx1] = 0

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_area = 0.0
        for cnt in contours:
            area = cv2.contourArea(cnt)
            _, _, bw, _ = cv2.boundingRect(cnt)
            if area >= min_area and bw <= int((x1 - x0) * 0.55) and area > best_area:
                best_area = area
                best = cnt

        vis = frame.copy()
        cv2.rectangle(vis, (x0, y0), (x1, y1), (255, 200, 0), 1)
        err_x = 0.0
        line_ok = False
        if best is not None:
            m = cv2.moments(best)
            if m["m00"] > 1e-3:
                cx = m["m10"] / m["m00"]
                cy = m["m01"] / m["m00"]
                err_x = max(-1.0, min(1.0, (cx - (x1 - x0) * 0.5) / ((x1 - x0) * 0.5)))
                line_ok = True
                cv2.circle(vis, (int(x0 + cx), int(y0 + cy)), 5, (0, 255, 0), -1)

        if ids is not None and len(ids) > 0:
            flat_ids = np.ravel(ids)
            for c_arr, mid_val in zip(corners, flat_ids):
                pts_f = np.asarray(c_arr, dtype=np.float32).reshape(-1, 2)
                pts = pts_f.astype(int)
                mid = int(mid_val)
                cv2.polylines(vis, [pts], True, (255, 0, 255), 2)
                side_px = sum(np.linalg.norm(pts_f[k] - pts_f[(k + 1) % 4]) for k in range(4)) / 4.0
                cv2.putText(
                    vis,
                    f"ID {mid} [{classify_aruco_id(mid)}] {side_px:.0f}px",
                    (int(pts[0][0]), max(15, int(pts[0][1]) - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.42,
                    (255, 0, 255),
                    1,
                )

        cv2.putText(
            vis,
            f"{mode} {w}x{h} | FPS:{ema_fps:.1f} | line:{int(line_ok)} err:{err_x:+.2f}",
            (6, 16),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.40,
            (0, 255, 255),
            1,
        )

        # Perbesar tampilan 2x (640x480) agar jelas di layar MacBook, sementara proses inti tetap 320x240
        vis_disp = cv2.resize(vis, (w * 2, h * 2), interpolation=cv2.INTER_NEAREST)
        mask_disp = cv2.resize(mask, (mask.shape[1] * 2, mask.shape[0] * 2), interpolation=cv2.INTER_NEAREST)
        cv2.imshow("Preview (Line + ArUco)", vis_disp)
        cv2.imshow("Line Binary Mask", mask_disp)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        elif key == ord("m"):
            mode = "HSV_SINGLE_COLOR" if mode == "DARK_GRAYSCALE" else "DARK_GRAYSCALE"
            print(f"[MODE] Beralih ke: {mode}")
        elif key == ord("s"):
            save_vision_yaml(
                args.save_path,
                {
                    "camera_device_path": saved_device,
                    "frame_width": args.width,
                    "frame_height": args.height,
                    "target_fps": args.fps,
                    "line_mode": mode,
                    "line_roi_y_start": y0_pct / 100.0,
                    "line_roi_y_end": y1_pct / 100.0,
                    "line_roi_x_start": 0.05,
                    "line_roi_x_end": 0.95,
                    "adaptive_block_size": block_size,
                    "adaptive_c": adaptive_c,
                    "dark_max_gray": dark_max,
                    "hsv_h_min": h_min,
                    "hsv_h_max": h_max,
                    "hsv_s_min": s_min,
                    "hsv_s_max": 255,
                    "hsv_v_min": v_min,
                    "hsv_v_max": 255,
                    "morph_kernel_size": 5,
                    "min_line_area_px": min_area,
                },
            )

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
