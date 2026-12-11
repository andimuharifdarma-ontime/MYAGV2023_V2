#!/usr/bin/env python3
"""
Viewer HTTP Ringan untuk Melihat Hasil Deteksi C++ line_vision_node di Raspberry Pi 4
dari Browser MacBook (http://<IP_PI>:8085/).
Zero external dependencies (pure Python 3 stdlib — bebas konflik NumPy/OpenCV Python di Pi 4).
"""

import argparse
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HTML_PAGE = """<!doctype html>
<html>
<head>
  <meta charset="utf-8" />
  <title>myAGV Line + ArUco Live Debug</title>
  <style>
    body { background: #111; color: #eee; font-family: -apple-system, sans-serif; text-align: center; margin: 20px; }
    img { max-width: 96vw; width: 860px; border: 2px solid #333; border-radius: 6px; image-rendering: pixelated; }
    .hint { color: #aaa; font-size: 13px; margin-top: 10px; }
  </style>
</head>
<body>
  <h3>myAGV 2023 - Live C++ line_vision_node (Pi 4 icSpring USB Webcam)</h3>
  <img id="feed" src="/frame.jpg" alt="Waiting for snapshot..." />
  <div class="hint">Kiri: Kamera + ROI + Titik Centroid Garis + Kotak ArUco &nbsp;|&nbsp; Kanan: Line Binary Mask (putih = garis terdeteksi)</div>
  <script>
    const img = document.getElementById('feed');
    setInterval(() => { img.src = '/frame.jpg?t=' + Date.now(); }, 250);
  </script>
</body>
</html>
""".encode("utf-8")


def make_handler(snapshot_path: str):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/" or self.path.startswith("/?"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(HTML_PAGE)
            elif self.path.startswith("/frame.jpg"):
                if not os.path.exists(snapshot_path):
                    self.send_response(404)
                    self.end_headers()
                    return
                with open(snapshot_path, "rb") as f:
                    data = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_response(404)
                self.end_headers()

        def log_message(self, format, *args):
            return

    return Handler


def main():
    parser = argparse.ArgumentParser(description="Serve C++ line_vision_node debug snapshot over HTTP")
    parser.add_argument("--snapshot", default="/tmp/line_vision_debug.jpg")
    parser.add_argument("--port", type=int, default=8085)
    args = parser.parse_args()
    server = ThreadingHTTPServer(("0.0.0.0", args.port), make_handler(args.snapshot))
    print(f"Live debug viewer active: http://0.0.0.0:{args.port}/ (serving {args.snapshot})")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
