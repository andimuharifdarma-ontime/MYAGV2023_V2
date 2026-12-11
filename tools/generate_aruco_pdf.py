#!/usr/bin/env python3
"""
Generator PDF Vektor Siap Cetak — ArUco Marker DICT_4X4_50
Proyek: myAGV 2023 Smart Screenhouse (Peta Kuadran 2x2 Vertikal)

- Menggunakan tabel bit resmi OpenCV 4.x `DICT_4X4_50` (50 ID pertama dari DICT_4X4_1000_BYTES).
- Zero external dependencies (pure Python 3 stdlib + PDF 1.4 pure vector).
- Skala fisik eksak 100% (1 mm = 72 / 25.4 pt) pada kertas A4 Portrait (210 x 297 mm).
- Menggambar kotak hitam penuh lalu menimpa sel putih (mencegah celah anti-aliasing saat cetak).
- Menyertakan Halaman 1 (Panduan Cetak + Penggaris Kalibrasi 10 cm + Denah 2x2 Vertikal).
"""

import argparse
import os
from typing import Dict, List, Tuple

MM_TO_PT = 72.0 / 25.4
A4_W_MM = 210.0
A4_H_MM = 297.0

# Exact OpenCV 4.x DICT_4X4_50 bytes (rotation 0: 2 bytes = 16 bits, row-major MSB first).
# Source: opencv/modules/objdetect/src/aruco/predefined_dictionaries.hpp (DICT_4X4_1000_BYTES[0..49])
DICT_4X4_50_ROT0: List[Tuple[int, int]] = [
    (181, 50),   # ID 0
    (15, 154),   # ID 1
    (51, 45),    # ID 2
    (153, 70),   # ID 3
    (84, 158),   # ID 4
    (121, 205),  # ID 5
    (158, 46),   # ID 6
    (196, 242),  # ID 7
    (254, 218),  # ID 8
    (207, 86),   # ID 9
    (249, 145),  # ID 10
    (17, 167),   # ID 11
    (14, 183),   # ID 12
    (42, 15),    # ID 13
    (36, 177),   # ID 14
    (38, 62),    # ID 15
    (70, 101),   # ID 16
    (102, 0),    # ID 17
    (108, 94),   # ID 18
    (118, 175),  # ID 19
    (134, 139),  # ID 20
    (176, 43),   # ID 21
    (204, 213),  # ID 22
    (221, 130),  # ID 23
    (254, 71),   # ID 24
    (148, 113),  # ID 25
    (172, 228),  # ID 26
    (165, 84),   # ID 27
    (33, 35),    # ID 28
    (52, 111),   # ID 29
    (68, 21),    # ID 30
    (87, 178),   # ID 31
    (158, 207),  # ID 32
    (240, 203),  # ID 33
    (8, 174),    # ID 34
    (9, 41),     # ID 35
    (24, 117),   # ID 36
    (4, 255),    # ID 37
    (13, 246),   # ID 38
    (28, 90),    # ID 39
    (23, 24),    # ID 40
    (42, 40),    # ID 41
    (50, 140),   # ID 42
    (56, 178),   # ID 43
    (36, 232),   # ID 44
    (46, 235),   # ID 45
    (45, 63),    # ID 46
    (75, 100),   # ID 47
    (80, 46),    # ID 48
    (80, 19),    # ID 49
]

# Daftar 15 Marker standar peta 2x2 Vertikal Smart Screenhouse
SCREENHOUSE_MARKERS: List[Tuple[int, str, str]] = [
    (0,  "HOME_BASE",    "Titik Awal / Parkir (Home)"),
    (1,  "PLOT_STOP",    "Petak / Tray 1 (Kiri-Atas)"),
    (2,  "PLOT_STOP",    "Petak / Tray 2 (Kanan-Atas)"),
    (3,  "PLOT_STOP",    "Petak / Tray 3 (Kiri-Bawah)"),
    (4,  "PLOT_STOP",    "Petak / Tray 4 (Kanan-Bawah)"),
    (10, "INTERSECTION", "Sudut Kiri-Atas (Belok 90)"),
    (11, "INTERSECTION", "Simpang-T Atas"),
    (12, "INTERSECTION", "Sudut Kanan-Atas (Belok 90)"),
    (13, "INTERSECTION", "Simpang-T Kiri"),
    (14, "INTERSECTION", "Simpang-4 Pusat Tengah"),
    (15, "INTERSECTION", "Simpang-T Kanan"),
    (16, "INTERSECTION", "Sudut Kiri-Bawah (Belok 90)"),
    (17, "INTERSECTION", "Simpang-T Bawah"),
    (18, "INTERSECTION", "Sudut Kanan-Bawah (Belok 90)"),
    (49, "HARD_STOP",    "Batas Akhir / Ujung Buntu"),
]


def unpack_4x4_bits(marker_id: int) -> List[List[int]]:
    """Return 4x4 matrix of bits (0=black, 1=white) matching cv::aruco::Dictionary::getMarkerBits."""
    if not (0 <= marker_id < len(DICT_4X4_50_ROT0)):
        raise ValueError(f"Marker ID {marker_id} out of range for DICT_4X4_50 (0..49)")
    b0, b1 = DICT_4X4_50_ROT0[marker_id]
    bits16 = [(b0 >> (7 - i)) & 1 for i in range(8)] + [(b1 >> (7 - i)) & 1 for i in range(8)]
    return [bits16[r * 4:(r + 1) * 4] for r in range(4)]


def pdf_escape(text: str) -> str:
    """Escape ASCII text for PDF literal string."""
    safe = (
        text.replace("—", "-")
        .replace("–", "-")
        .replace("×", "x")
        .replace("°", " deg")
        .replace("→", "->")
        .replace("↔", "<->")
    )
    return safe.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")


class SimpleVectorPDF:
    """Minimal, exact PDF 1.4 writer with Helvetica & Helvetica-Bold built-in fonts."""

    def __init__(self, width_mm: float = A4_W_MM, height_mm: float = A4_H_MM):
        self.w_mm = width_mm
        self.h_mm = height_mm
        self.w_pt = width_mm * MM_TO_PT
        self.h_pt = height_mm * MM_TO_PT
        self.pages: List[List[str]] = []

    def new_page(self) -> List[str]:
        ops: List[str] = []
        self.pages.append(ops)
        return ops

    def _y(self, top_mm: float) -> float:
        """Convert top-down millimeter coordinate to PDF bottom-up points."""
        return (self.h_mm - top_mm) * MM_TO_PT

    def rect_fill(self, ops: List[str], x_mm: float, top_mm: float, w_mm: float, h_mm: float, gray: float = 0.0) -> None:
        x = x_mm * MM_TO_PT
        y = (self.h_mm - top_mm - h_mm) * MM_TO_PT
        w = w_mm * MM_TO_PT
        h = h_mm * MM_TO_PT
        ops.append(f"q {gray:.3f} g {x:.3f} {y:.3f} {w:.3f} {h:.3f} re f Q")

    def rect_stroke(
        self,
        ops: List[str],
        x_mm: float,
        top_mm: float,
        w_mm: float,
        h_mm: float,
        gray: float = 0.5,
        lw_pt: float = 0.5,
        dashed: bool = False,
    ) -> None:
        x = x_mm * MM_TO_PT
        y = (self.h_mm - top_mm - h_mm) * MM_TO_PT
        w = w_mm * MM_TO_PT
        h = h_mm * MM_TO_PT
        dash_cmd = "[3 3] 0 d " if dashed else ""
        ops.append(f"q {gray:.3f} G {lw_pt:.2f} w {dash_cmd}{x:.3f} {y:.3f} {w:.3f} {h:.3f} re S Q")

    def line(
        self,
        ops: List[str],
        x1_mm: float,
        y1_mm: float,
        x2_mm: float,
        y2_mm: float,
        gray: float = 0.0,
        lw_pt: float = 0.75,
        dashed: bool = False,
    ) -> None:
        dash_cmd = "[3 2] 0 d " if dashed else ""
        ops.append(
            f"q {gray:.3f} G {lw_pt:.2f} w {dash_cmd}"
            f"{x1_mm * MM_TO_PT:.3f} {self._y(y1_mm):.3f} m "
            f"{x2_mm * MM_TO_PT:.3f} {self._y(y2_mm):.3f} l S Q"
        )

    def text(
        self,
        ops: List[str],
        x_mm: float,
        top_mm: float,
        s: str,
        size_pt: float = 10.0,
        bold: bool = False,
        gray: float = 0.0,
        align: str = "left",
    ) -> None:
        font = "/F2" if bold else "/F1"
        esc = pdf_escape(s)
        # Approximate Helvetica character width for centering/right-aligning cleanly
        approx_w_pt = len(esc) * size_pt * (0.54 if bold else 0.50)
        x_pt = x_mm * MM_TO_PT
        if align == "center":
            x_pt -= approx_w_pt / 2.0
        elif align == "right":
            x_pt -= approx_w_pt
        y_pt = self._y(top_mm)
        ops.append(f"q {gray:.3f} g BT {font} {size_pt:.1f} Tf {x_pt:.3f} {y_pt:.3f} Td ({esc}) Tj ET Q")

    def draw_aruco_sticker(
        self,
        ops: List[str],
        marker_id: int,
        category: str,
        description: str,
        center_x_mm: float,
        top_cut_mm: float,
        marker_mm: float,
        quiet_mm: float,
    ) -> None:
        """
        Draw one print-ready ArUco DICT_4X4_50 sticker:
        - Dashed cut border at (marker_mm + 2*quiet_mm)
        - Pure white quiet zone (no markings inside)
        - Solid black marker square overlaid with crisp white 1-bits (zero anti-aliasing seams)
        - Orientation arrow & ID metadata strictly OUTSIDE the cut border
        """
        total_mm = marker_mm + 2.0 * quiet_mm
        cut_left = center_x_mm - total_mm / 2.0
        cut_top = top_cut_mm
        marker_left = cut_left + quiet_mm
        marker_top = cut_top + quiet_mm

        # Label & UP/NORTH arrow ABOVE cut border (strictly outside quiet zone)
        compact = total_mm <= 90.0 or total_mm >= 125.0
        top_label_offset = 2.6 if total_mm <= 90.0 else (3.2 if total_mm >= 125.0 else 4.0)
        self.text(
            ops,
            center_x_mm,
            cut_top - top_label_offset,
            f"^ ATAS / UTARA ^ | ID {marker_id}" if total_mm <= 90.0 else f"^  ATAS / UTARA  ^   |   DICT_4X4_50  ID {marker_id}",
            size_pt=7.5 if total_mm <= 90.0 else (8.5 if total_mm >= 125.0 else 9.0),
            bold=True,
            gray=0.25,
            align="center",
        )

        # Cut box (light dashed) + corner crop marks
        self.rect_stroke(ops, cut_left, cut_top, total_mm, total_mm, gray=0.65, lw_pt=0.5, dashed=True)
        crop = 3.0 if total_mm <= 90.0 else 4.0
        for cx, dx in [(cut_left, -crop), (cut_left + total_mm, crop)]:
            for cy, dy in [(cut_top, -crop), (cut_top + total_mm, crop)]:
                self.line(ops, cx, cy, cx + dx, cy, gray=0.35, lw_pt=0.5)
                self.line(ops, cx, cy, cx, cy + dy, gray=0.35, lw_pt=0.5)

        # Solid black background for full 6x6 ArUco grid (eliminates hairline gaps between black cells)
        self.rect_fill(ops, marker_left, marker_top, marker_mm, marker_mm, gray=0.0)

        # Overlay white cells for 4x4 inner bits where bit == 1
        cell_mm = marker_mm / 6.0
        bits = unpack_4x4_bits(marker_id)
        for r in range(4):
            for c in range(4):
                if bits[r][c] == 1:
                    wx = marker_left + (c + 1) * cell_mm
                    wy = marker_top + (r + 1) * cell_mm
                    self.rect_fill(ops, wx, wy, cell_mm, cell_mm, gray=1.0)

        # Metadata BELOW cut border (strictly outside quiet zone)
        if total_mm <= 90.0:
            self.text(
                ops,
                center_x_mm,
                cut_top + total_mm + 3.6,
                f"ID {marker_id} - {description}",
                size_pt=7.2,
                bold=True,
                gray=0.15,
                align="center",
            )
            self.text(
                ops,
                center_x_mm,
                cut_top + total_mm + 6.6,
                f"[{category}] {marker_mm:.0f}mm / potong {total_mm:.0f}mm",
                size_pt=6.3,
                bold=False,
                gray=0.45,
                align="center",
            )
        elif compact:
            # Compact single-line caption for 10cm stickers so margins stay completely clean
            self.text(
                ops,
                center_x_mm,
                cut_top + total_mm + 4.0,
                f"ID {marker_id} [{category}] - {description}  ({marker_mm:.0f}mm / potong {total_mm:.0f}mm)",
                size_pt=7.8,
                bold=True,
                gray=0.15,
                align="center",
            )
        else:
            self.text(
                ops,
                center_x_mm,
                cut_top + total_mm + 4.8,
                f"ID {marker_id} [{category}] - {description}",
                size_pt=8.5,
                bold=True,
                gray=0.15,
                align="center",
            )
            self.text(
                ops,
                center_x_mm,
                cut_top + total_mm + 8.6,
                f"Ukuran Marker: {marker_mm:.0f}x{marker_mm:.0f} mm  |  Total Potong (+Quiet Zone {quiet_mm:.0f} mm): {total_mm:.0f}x{total_mm:.0f} mm",
                size_pt=7.2,
                bold=False,
                gray=0.45,
                align="center",
            )

    def draw_cover_page(self, marker_mm: float, quiet_mm: float, per_page: int = 2) -> None:
        ops = self.new_page()
        total_mm = marker_mm + 2.0 * quiet_mm
        total_pages = 1 + (len(SCREENHOUSE_MARKERS) + per_page - 1) // per_page

        # Header
        self.text(ops, 15, 18, "STIKER ARUCO MARKER - MYAGV 2023 SMART SCREENHOUSE", size_pt=13.5, bold=True)
        self.text(
            ops,
            15,
            24,
            f"Dictionary: OpenCV DICT_4X4_50  |  Ukuran Marker: {marker_mm:.0f}x{marker_mm:.0f} mm  |  Total Stiker: {total_mm:.0f}x{total_mm:.0f} mm (A4 100%)",
            size_pt=8.5,
            gray=0.3,
        )
        self.line(ops, 15, 27, 195, 27, gray=0.2, lw_pt=1.0)

        # Print instructions box
        self.rect_stroke(ops, 15, 31, 180, 38, gray=0.3, lw_pt=0.7)
        self.text(ops, 19, 37, "ATURAN WAJIB CETAK & PEMASANGAN (DIGITAL PRINTING):", size_pt=9.5, bold=True)
        rules = [
            "1. SKALA CETAK: Wajib 'Actual Size / 100%' (MATIKAN Fit-to-Page / Shrink-to-Fit). Cek penggaris 10 cm di bawah.",
            "2. BAHAN STIKER: Vinyl Putih OPAQUE (tidak tembus pandang) + Laminasi DOFF / MATTE (DILARANG GLOSSY).",
            f"3. POTONG STIKER: Potong tepat di garis putus-putus luar. JANGAN buang bingkai putih (Quiet Zone {quiet_mm:.0f} mm)!",
            "4. ORIENTASI: Tempel seluruh stiker dengan panah '^ ATAS / UTARA ^' menghadap arah Utara yang seragam.",
            "5. UJI AWAL: Disarankan cetak uji 1-2 halaman di kertas HVS biasa terlebih dahulu sebelum cetak vinyl massal.",
        ]
        y = 43.0
        for r in rules:
            self.text(ops, 19, y, r, size_pt=8.0, gray=0.15)
            y += 5.2

        # Vertical 2x2 Map Diagram (Left half) + ID Table (Right half)
        self.text(ops, 15, 77, "DENAH PEMASANGAN 2x2 VERTIKAL (PORTRAIT)", size_pt=9.5, bold=True)
        self.text(ops, 102, 77, f"DAFTAR 15 ID ARUCO (HALAMAN 2 - {total_pages})", size_pt=9.5, bold=True)

        # Draw vertical 2x2 map frame
        mx0, my0 = 24.0, 88.0
        col_w = 29.0   # narrower horizontal
        row_h = 60.0   # taller vertical (portrait!)
        xs = [mx0, mx0 + col_w, mx0 + 2 * col_w]
        ys = [my0, my0 + row_h, my0 + 2 * row_h]

        # North indicator
        self.text(ops, xs[1], my0 - 5.0, "^ UTARA (ATAS) ^", size_pt=7.5, bold=True, gray=0.3, align="center")

        # Grid road lines (vertical & horizontal)
        for x in xs:
            self.line(ops, x, ys[0], x, ys[2], gray=0.15, lw_pt=1.5)
        for yline in ys:
            self.line(ops, xs[0], yline, xs[2], yline, gray=0.15, lw_pt=1.5)

        # Plot labels inside 4 vertical rectangles
        plots = [
            (xs[0] + col_w / 2, ys[0] + row_h / 2, "PETAK 1", "(Kiri-Atas)"),
            (xs[1] + col_w / 2, ys[0] + row_h / 2, "PETAK 2", "(Kanan-Atas)"),
            (xs[0] + col_w / 2, ys[1] + row_h / 2, "PETAK 3", "(Kiri-Bawah)"),
            (xs[1] + col_w / 2, ys[1] + row_h / 2, "PETAK 4", "(Kanan-Bawah)"),
        ]
        for px, py, title, sub in plots:
            self.rect_fill(ops, px - 11.5, py - 18.0, 23.0, 36.0, gray=0.94)
            self.text(ops, px, py - 1.0, title, size_pt=7.5, bold=True, gray=0.25, align="center")
            self.text(ops, px, py + 4.0, sub, size_pt=6.5, gray=0.45, align="center")

        # Draw node badges on vertical map
        def draw_badge(bx: float, by: float, label: str, fill_gray: float = 0.0, text_gray: float = 1.0) -> None:
            bw, bh = 8.4, 5.6
            self.rect_fill(ops, bx - bw / 2, by - bh / 2, bw, bh, gray=fill_gray)
            self.rect_stroke(ops, bx - bw / 2, by - bh / 2, bw, bh, gray=0.0, lw_pt=0.5)
            self.text(ops, bx, by + 1.1, label, size_pt=7.0, bold=True, gray=text_gray, align="center")

        # 9 intersections (ID 10..18)
        intersections = [
            (xs[0], ys[0], "10"), (xs[1], ys[0], "11"), (xs[2], ys[0], "12"),
            (xs[0], ys[1], "13"), (xs[1], ys[1], "14"), (xs[2], ys[1], "15"),
            (xs[0], ys[2], "16"), (xs[1], ys[2], "17"), (xs[2], ys[2], "18"),
        ]
        for bx, by, lbl in intersections:
            draw_badge(bx, by, lbl, fill_gray=1.0, text_gray=0.0)

        # 4 plot stop markers (ID 1..4) along vertical sides (adjustable in map_2x2.yaml)
        plot_nodes = [
            (xs[0], ys[0] + row_h / 2, "1"),
            (xs[2], ys[0] + row_h / 2, "2"),
            (xs[0], ys[1] + row_h / 2, "3"),
            (xs[2], ys[1] + row_h / 2, "4"),
        ]
        for bx, by, lbl in plot_nodes:
            draw_badge(bx, by, lbl, fill_gray=0.15, text_gray=1.0)

        # Home node (ID 0) near bottom
        draw_badge(xs[0] + col_w * 0.5, ys[2], "0", fill_gray=0.4, text_gray=1.0)
        self.text(ops, xs[0] + col_w * 0.5, ys[2] + 7.5, "Home (ID 0)", size_pt=7.0, bold=True, align="center")

        # Map legend note
        self.text(ops, 15, 223, "Keterangan:", size_pt=7.5, bold=True)
        self.text(ops, 15, 228, "- Kotak Hitam [1]-[4] : Titik Henti Tray 1-4", size_pt=7.2, gray=0.25)
        self.text(ops, 15, 232.5, "- Kotak Putih [10]-[18]: 9 Persimpangan 2x2", size_pt=7.2, gray=0.25)
        self.text(ops, 15, 237, "- Posisi aktual [0]-[4] fleksibel di map_2x2.yaml", size_pt=7.0, gray=0.4)

        # ID List Table on Right Half
        ty = 84.0
        self.rect_fill(ops, 102, ty - 4.0, 93, 6.0, gray=0.90)
        self.text(ops, 104, ty, "ID", size_pt=7.5, bold=True)
        self.text(ops, 114, ty, "Kategori", size_pt=7.5, bold=True)
        self.text(ops, 138, ty, "Lokasi / Peran", size_pt=7.5, bold=True)
        ty += 6.2
        for idx, (mid, cat, desc) in enumerate(SCREENHOUSE_MARKERS):
            page_num = 2 + (idx // per_page)
            self.text(ops, 104, ty, f"{mid:2d}", size_pt=7.5, bold=True)
            self.text(ops, 114, ty, cat, size_pt=7.0, gray=0.25)
            short_desc = desc if len(desc) <= 32 else desc[:30] + ".."
            self.text(ops, 138, ty, f"{short_desc} (Hal.{page_num})", size_pt=6.8, gray=0.15)
            self.line(ops, 102, ty + 2.2, 195, ty + 2.2, gray=0.88, lw_pt=0.3)
            ty += 8.5

        # 100 mm (10 cm) Calibration Ruler at bottom of Cover Page
        rx0, ry0 = 55.0, 260.0
        self.text(
            ops,
            105.0,
            ry0 - 6.0,
            "PENGGARIS KALIBRASI SKALA CETAK: UKUR GARIS DI BAWAH HARUS TEPAT 100 mm (10.0 cm)",
            size_pt=8.0,
            bold=True,
            align="center",
        )
        self.line(ops, rx0, ry0, rx0 + 100.0, ry0, gray=0.0, lw_pt=1.2)
        for mm in range(0, 101, 5):
            tick_h = 6.0 if mm % 10 == 0 else 3.5
            self.line(ops, rx0 + mm, ry0, rx0 + mm, ry0 + tick_h, gray=0.0, lw_pt=0.8 if mm % 10 == 0 else 0.5)
            if mm % 10 == 0:
                self.text(ops, rx0 + mm, ry0 + 10.5, f"{mm // 10}", size_pt=7.5, bold=(mm in (0, 50, 100)), align="center")
        self.text(ops, rx0 + 104.0, ry0 + 10.5, "cm", size_pt=7.5, bold=True)

        # Footer
        self.text(
            ops,
            105.0,
            286.0,
            f"myAGV 2023 Smart Screenhouse V.2.0  |  Halaman 1 (Panduan & Denah) — Halaman 2-{total_pages} (15 Marker Siap Cetak)",
            size_pt=7.2,
            gray=0.45,
            align="center",
        )

    def save(self, output_path: str) -> None:
        objects: List[bytes] = []

        def add_obj(data: bytes) -> int:
            objects.append(data)
            return len(objects)

        # 1: Catalog (placeholder), 2: Pages (placeholder), 3: Helvetica, 4: Helvetica-Bold
        add_obj(b"")  # id 1
        add_obj(b"")  # id 2
        font1_id = add_obj(b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>")
        font2_id = add_obj(b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>")

        page_ids: List[int] = []
        for ops in self.pages:
            stream = ("\n".join(ops) + "\n").encode("ascii")
            content_id = add_obj(
                f"<< /Length {len(stream)} >>\nstream\n".encode("ascii") + stream + b"endstream"
            )
            page_dict = (
                f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {self.w_pt:.3f} {self.h_pt:.3f}] "
                f"/Resources << /Font << /F1 {font1_id} 0 R /F2 {font2_id} 0 R >> >> "
                f"/Contents {content_id} 0 R >>"
            ).encode("ascii")
            page_ids.append(add_obj(page_dict))

        kids = " ".join(f"{pid} 0 R" for pid in page_ids)
        objects[0] = b"<< /Type /Catalog /Pages 2 0 R >>"
        objects[1] = f"<< /Type /Pages /Kids [ {kids} ] /Count {len(page_ids)} >>".encode("ascii")

        os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
        with open(output_path, "wb") as f:
            f.write(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
            offsets: List[int] = [0]
            for idx, obj in enumerate(objects, start=1):
                offsets.append(f.tell())
                f.write(f"{idx} 0 obj\n".encode("ascii"))
                f.write(obj)
                f.write(b"\nendobj\n")

            xref_pos = f.tell()
            f.write(f"xref\n0 {len(objects) + 1}\n".encode("ascii"))
            f.write(b"0000000000 65535 f \n")
            for off in offsets[1:]:
                f.write(f"{off:010d} 00000 n \n".encode("ascii"))
            f.write(
                f"trailer\n<< /Size {len(objects) + 1} /Root 1 0 R >>\nstartxref\n{xref_pos}\n%%EOF\n".encode("ascii")
            )


def build_aruco_pdf(output_path: str, marker_mm: float = 100.0, quiet_mm: float = 15.0) -> None:
    total_mm = marker_mm + 2.0 * quiet_mm
    if total_mm > 195.0:
        raise ValueError(f"Sticker total size {total_mm} mm exceeds printable A4 width.")

    # Auto-select clean grid packing on A4 Portrait (210 x 297 mm)
    if total_mm <= 84.0:
        cols, rows = 2, 3
        gap_x, gap_y = 18.0, 15.5
    elif total_mm <= 90.0:
        cols, rows = 2, 2
        gap_x, gap_y = 16.0, 26.0
    elif total_mm >= 125.0:
        cols, rows = 1, 2
        gap_x, gap_y = 0.0, 14.5
    else:
        cols, rows = 1, 2
        gap_x, gap_y = 0.0, 24.0

    per_page = cols * rows
    pdf = SimpleVectorPDF(A4_W_MM, A4_H_MM)
    pdf.draw_cover_page(marker_mm=marker_mm, quiet_mm=quiet_mm, per_page=per_page)

    block_w = cols * total_mm + (cols - 1) * gap_x
    first_left = (A4_W_MM - block_w) / 2.0
    col_centers = [first_left + c * (total_mm + gap_x) + total_mm / 2.0 for c in range(cols)]

    if total_mm >= 125.0:
        row_tops = [11.0, 155.5]
    else:
        block_h = rows * total_mm + (rows - 1) * gap_y
        first_top = (A4_H_MM - 8.0 - block_h) / 2.0
        row_tops = [first_top + r * (total_mm + gap_y) for r in range(rows)]

    total_pages = 1 + (len(SCREENHOUSE_MARKERS) + per_page - 1) // per_page

    for i in range(0, len(SCREENHOUSE_MARKERS), per_page):
        ops = pdf.new_page()
        page_num = 2 + (i // per_page)
        batch = SCREENHOUSE_MARKERS[i:i + per_page]
        for slot_idx, (mid, cat, desc) in enumerate(batch):
            r = slot_idx // cols
            c = slot_idx % cols
            pdf.draw_aruco_sticker(
                ops=ops,
                marker_id=mid,
                category=cat,
                description=desc,
                center_x_mm=col_centers[c],
                top_cut_mm=row_tops[r],
                marker_mm=marker_mm,
                quiet_mm=quiet_mm,
            )
        if total_mm >= 125.0:
            pdf.text(
                ops,
                A4_W_MM - 10.0,
                7.5,
                f"Hal. {page_num}/{total_pages} | 100% Scale",
                size_pt=7.0,
                gray=0.45,
                align="right",
            )
        else:
            pdf.text(
                ops,
                A4_W_MM / 2.0,
                A4_H_MM - 5.0,
                f"myAGV 2023 DICT_4X4_50 ({marker_mm:.0f}x{marker_mm:.0f} mm + Quiet Zone {quiet_mm:.0f} mm)  |  Cetak Skala 100% Actual Size  |  Halaman {page_num}/{total_pages}",
                size_pt=7.0,
                gray=0.45,
                align="center",
            )

    pdf.save(output_path)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate print-ready A4 PDF of OpenCV DICT_4X4_50 ArUco markers.")
    parser.add_argument("--size-mm", type=float, default=100.0, help="Black marker square size in mm (default: 100)")
    parser.add_argument("--quiet-mm", type=float, default=15.0, help="White quiet zone margin per side in mm (default: 15)")
    parser.add_argument("--output", required=True, help="Output PDF path")
    args = parser.parse_args()
    build_aruco_pdf(args.output, marker_mm=args.size_mm, quiet_mm=args.quiet_mm)
    print(f"Generated: {args.output} ({args.size_mm:.0f}x{args.size_mm:.0f} mm, quiet={args.quiet_mm:.0f} mm)")


if __name__ == "__main__":
    main()
