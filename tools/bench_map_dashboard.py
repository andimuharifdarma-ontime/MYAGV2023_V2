#!/usr/bin/env python3
"""
Dashboard Live Peta 2x2 Vertikal + Editor Custom Tata Letak ArUco (12 Slot Ruas)
+ Reset E-Stop -> IDLE Instan (< 50 ms) untuk myAGV 2023.

Cara jalankan di Pi 4 (saat stage1_standalone.launch.py aktif):
  source /opt/ros/humble/setup.bash && source ~/myagv_v2_ws/install/setup.bash
  python3 ~/myagv_v2_ws/tools/bench_map_dashboard.py --port 8086 --snapshot /tmp/myagv_vision_debug.jpg
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import sys
import threading
import time

# Izinkan import langsung GraphRouter tanpa tergantung site-packages
_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
_FSM_PKG_ROOT = os.path.join(_REPO_ROOT, "src", "myagv_mission_fsm")
if os.path.isdir(_FSM_PKG_ROOT) and _FSM_PKG_ROOT not in sys.path:
    sys.path.insert(0, _FSM_PKG_ROOT)

from myagv_interfaces.msg import EstopCmd, InspectCmd, MissionCmd
from myagv_mission_fsm.graph_router import (
    DEFAULT_BASE_INTERSECTIONS,
    DEFAULT_SEGMENTS,
    GraphRouter,
    build_segment_map_dict,
    validate_aruco_placements,
)
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import yaml


HTML_PAGE = """<!DOCTYPE html>
<html lang="id">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>myAGV 2023 — Live Peta 2x2 Custom ArUco</title>
  <style>
    * { box-sizing: border-box; }
    body { margin: 0; font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif; background: #0f172a; color: #e2e8f0; padding: 14px; }
    h2 { margin: 0 0 12px 0; font-size: 18px; display: flex; align-items: center; gap: 10px; flex-wrap: wrap; }
    .badge { padding: 4px 10px; border-radius: 999px; font-size: 12px; font-weight: 700; letter-spacing: 0.4px; }
    .st-IDLE { background: #334155; color: #e2e8f0; }
    .st-LANE_FOLLOWING { background: #16a34a; color: #fff; }
    .st-INTERSECTION_TURN { background: #d97706; color: #fff; }
    .st-STOP_AND_INSPECT { background: #2563eb; color: #fff; }
    .st-PAUSED { background: #7c3aed; color: #fff; }
    .st-EMERGENCY_STOP { background: #dc2626; color: #fff; }
    .grid { display: grid; grid-template-columns: 400px 1fr; gap: 14px; align-items: start; }
    @media (max-width: 960px) { .grid { grid-template-columns: 1fr; } }
    .card { background: #1e293b; border: 1px solid #334155; border-radius: 10px; padding: 14px; }
    .card h3 { margin: 0 0 8px 0; font-size: 13px; text-transform: uppercase; letter-spacing: 0.6px; color: #94a3b8; display: flex; justify-content: space-between; align-items: center; gap: 8px; }
    svg { width: 100%; height: auto; background: #0b1220; border-radius: 8px; border: 1px solid #334155; user-select: none; }
    .slot-hit { cursor: pointer; }
    .slot-hit:hover .slot-ring { stroke: #38bdf8; stroke-width: 2.5; }
    .cam-img { width: 100%; border-radius: 8px; border: 1px solid #334155; image-rendering: pixelated; background: #000; min-height: 220px; }
    .btn-row { display: flex; flex-wrap: wrap; gap: 7px; margin-top: 9px; }
    button { border: none; border-radius: 7px; padding: 8px 12px; font-size: 12.5px; font-weight: 600; cursor: pointer; color: #fff; background: #2563eb; transition: filter 0.12s, opacity 0.12s; }
    button:hover:not(:disabled) { filter: brightness(1.12); }
    button:disabled { opacity: 0.4; cursor: not-allowed; }
    .btn-green { background: #16a34a; }
    .btn-amber { background: #d97706; }
    .btn-slate { background: #475569; }
    .btn-purple { background: #7c3aed; }
    .btn-cyan { background: #0284c7; }
    .btn-red { background: #dc2626; font-weight: 800; }
    .btn-outline { background: transparent; border: 1px solid #475569; color: #cbd5e1; }
    .btn-active { outline: 2px solid #38bdf8; outline-offset: 1px; }
    .metrics { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-top: 10px; }
    .metric { background: #0f172a; border: 1px solid #334155; border-radius: 7px; padding: 8px 10px; }
    .metric .k { font-size: 11px; color: #94a3b8; }
    .metric .v { font-size: 16px; font-weight: 700; margin-top: 2px; font-variant-numeric: tabular-nums; }
    .box { margin-top: 10px; padding: 9px 11px; background: #0f172a; border: 1px solid #334155; border-radius: 8px; font-size: 12px; color: #cbd5e1; line-height: 1.5; }
    .box-warn { border-color: #d97706; background: #1c1917; color: #fcd34d; }
    .box-ok { border-color: #16a34a; background: #052e16; color: #86efac; }
    .editor-panel { margin-top: 10px; padding: 10px 12px; background: #0b1220; border: 1px solid #38bdf8; border-radius: 8px; }
    .editor-title { font-size: 12px; font-weight: 700; color: #38bdf8; margin-bottom: 6px; }
    .hint { font-size: 11.5px; color: #94a3b8; margin: 4px 0 0 0; }
    .toast { margin-top: 8px; font-size: 12px; color: #38bdf8; min-height: 18px; }
    .pill-sync { font-size: 11px; padding: 2px 8px; border-radius: 999px; font-weight: 700; }
    .sync-ok { background: #14532d; color: #86efac; }
    .sync-dirty { background: #78350f; color: #fde68a; }
    .sync-empty { background: #334155; color: #cbd5e1; }
  </style>
</head>
<body>
  <h2>
    myAGV 2023 — Live Peta 2x2 Custom ArUco
    <span id="stateBadge" class="badge st-IDLE">IDLE</span>
    <span id="syncPill" class="pill-sync sync-empty">Peta Kosong</span>
  </h2>

  <div class="grid">
    <div class="card">
      <h3>
        <span>Peta 2x2 (Klik Titik + Untuk Atur ArUco)</span>
      </h3>
      <svg id="mapSvg" viewBox="0 0 360 540"></svg>

      <!-- Editor Slot Terpilih -->
      <div id="slotEditor" class="editor-panel" style="display:none;">
        <div class="editor-title" id="slotEditorTitle">Pilih kartu ArUco untuk ruas ini:</div>
        <div class="btn-row" style="margin-top:4px;">
          <button class="btn-purple" onclick="assignCard(0, 'HOME_BASE', 0, 'Home (ID 0)')">Home (ID 0)</button>
          <button class="btn-green" onclick="assignCard(1, 'PLOT_STOP', 1, 'Tray 1')">Tray 1 (ID 1)</button>
          <button class="btn-green" onclick="assignCard(2, 'PLOT_STOP', 2, 'Tray 2')">Tray 2 (ID 2)</button>
          <button class="btn-green" onclick="assignCard(3, 'PLOT_STOP', 3, 'Tray 3')">Tray 3 (ID 3)</button>
          <button class="btn-green" onclick="assignCard(4, 'PLOT_STOP', 4, 'Tray 4')">Tray 4 (ID 4)</button>
        </div>
        <div class="btn-row" style="margin-top:6px;">
          <button class="btn-slate" onclick="clearSelectedSlot()">Kosongkan Titik Ini</button>
          <button class="btn-outline" onclick="closeSlotEditor()">Tutup</button>
        </div>
        <p class="hint">Jika ID yang sama sudah ada di ruas lain, kartu otomatis dipindah ke ruas ini.</p>
      </div>

      <!-- Pengaturan Arah Hadap Awal Home & Simpan -->
      <div class="box">
        <div style="font-weight:700; color:#e2e8f0; margin-bottom:5px;">Arah Hadap Awal Robot di Home (ID 0):</div>
        <div class="btn-row" style="margin-top:4px;">
          <button id="hdNORTH" class="btn-outline" onclick="setHeading('NORTH')">Utara &#8593;</button>
          <button id="hdEAST" class="btn-outline" onclick="setHeading('EAST')">Timur &#8594;</button>
          <button id="hdSOUTH" class="btn-outline" onclick="setHeading('SOUTH')">Selatan &#8595;</button>
          <button id="hdWEST" class="btn-outline" onclick="setHeading('WEST')">Barat &#8592;</button>
        </div>
        <div class="btn-row" style="margin-top:10px;">
          <button id="btnSaveMap" class="btn-green" onclick="saveMapToRobot()">Simpan &amp; Sinkronkan ke Robot</button>
          <button class="btn-slate" onclick="clearAllSlots()">Kosongkan Peta</button>
        </div>
        <p class="hint" id="mapStatusHint">Klik titik <b>+</b> di peta (termasuk 4 ruas tengah) untuk menaruh kartu ArUco, lalu klik <b>Simpan &amp; Sinkronkan ke Robot</b>.</p>
      </div>

      <div class="box" id="routeInfo">Menunggu data dari mission_fsm_node...</div>
    </div>

    <div class="card">
      <h3>Kamera Lantai icSpring + Binary Mask</h3>
      <img id="camFeed" class="cam-img" src="/frame.jpg" alt="Menunggu frame kamera..." />

      <div class="metrics">
        <div class="metric"><div class="k">vx (Maju m/s)</div><div class="v" id="mVx">0.00</div></div>
        <div class="metric"><div class="k">vy (Strafe m/s)</div><div class="v" id="mVy">0.00</div></div>
        <div class="metric"><div class="k">wz (Putar rad/s)</div><div class="v" id="mWz">0.00</div></div>
        <div class="metric"><div class="k">ArUco Aktif</div><div class="v" id="mAruco">-1</div></div>
        <div class="metric"><div class="k">Error Garis (X)</div><div class="v" id="mErr">0.00</div></div>
        <div class="metric"><div class="k">FPS / Error Code</div><div class="v" id="mFps">0.0</div></div>
      </div>

      <h3 style="margin-top: 14px;">Kontrol Navigasi &amp; Keselamatan</h3>
      <div id="emptyMapWarn" class="box box-warn" style="display:none; margin-top:4px; margin-bottom:8px;">
        Peta belum memiliki titik <b>Home (ID 0)</b> / <b>Tray</b> tersimpan. Klik titik <b>+</b> di peta kiri untuk memasang kartu ArUco, lalu klik <b>Simpan &amp; Sinkronkan ke Robot</b>.
      </div>
      <div class="btn-row">
        <button id="btnPatrol" onclick="sendCmd('mission', {action:'START_PATROL'})">Patroli Semua Tray</button>
        <button id="btnTray1" onclick="sendCmd('mission', {action:'GOTO_PLOTS', plots:[1]})">Ke Tray 1</button>
        <button id="btnTray2" onclick="sendCmd('mission', {action:'GOTO_PLOTS', plots:[2]})">Ke Tray 2</button>
        <button id="btnTray3" onclick="sendCmd('mission', {action:'GOTO_PLOTS', plots:[3]})">Ke Tray 3</button>
        <button id="btnTray4" onclick="sendCmd('mission', {action:'GOTO_PLOTS', plots:[4]})">Ke Tray 4</button>
      </div>
      <div class="btn-row">
        <button class="btn-green" onclick="sendInspectDone()">Inspect Done (Lanjut)</button>
        <button id="btnHome" class="btn-slate" onclick="sendCmd('mission', {action:'RETURN_HOME'})">Pulang ke Home (ID 0)</button>
        <button class="btn-amber" onclick="sendCmd('mission', {action:'PAUSE'})">Pause</button>
        <button class="btn-amber" onclick="sendCmd('mission', {action:'RESUME'})">Resume</button>
        <button class="btn-slate" onclick="sendCmd('mission', {action:'CANCEL_MISSION'})">Cancel Misi</button>
      </div>
      <div class="btn-row">
        <button class="btn-red" onclick="sendCmd('estop', {action:'STOP', reason:'REMOTE_ESTOP'})">E-STOP DARURAT</button>
        <button class="btn-cyan" onclick="sendCmd('estop', {action:'RESET', reason:'dashboard_instant_reset'})">Reset E-Stop -&gt; IDLE (Instan)</button>
      </div>
      <div class="toast" id="toast"></div>
    </div>
  </div>

  <script>
    let latestState = null;
    let mapLayout = __INITIAL_MAP_JSON__;
    let draftPlacements = JSON.parse(JSON.stringify(mapLayout.placements || []));
    let draftHeading = (mapLayout.map_info && mapLayout.map_info.default_start_heading) || 'NORTH';
    let isDirty = false;
    let selectedSegment = null;

    function toSvg(x, y) {
      return [55 + (x / 4.0) * 250, 45 + (y / 8.0) * 450];
    }

    function headingAngleDeg(h) {
      if (h === 'NORTH') return -90;
      if (h === 'EAST') return 0;
      if (h === 'SOUTH') return 90;
      if (h === 'WEST') return 180;
      return -90;
    }

    function updateHeadingButtons() {
      for (const h of ['NORTH', 'EAST', 'SOUTH', 'WEST']) {
        const el = document.getElementById('hd' + h);
        if (!el) continue;
        el.className = (draftHeading === h) ? 'btn-cyan btn-active' : 'btn-outline';
      }
    }

    function setHeading(h) {
      draftHeading = h;
      isDirty = true;
      updateHeadingButtons();
      updateSyncPill();
      renderMap(latestState);
    }

    function selectSegment(segId) {
      selectedSegment = segId;
      const seg = (mapLayout.segments || {})[segId];
      const title = seg ? `Atur Kartu ArUco di Ruas: ${seg.label}` : `Atur Kartu ArUco di Ruas: ${segId}`;
      document.getElementById('slotEditorTitle').textContent = title;
      document.getElementById('slotEditor').style.display = 'block';
      renderMap(latestState);
    }

    function closeSlotEditor() {
      selectedSegment = null;
      document.getElementById('slotEditor').style.display = 'none';
      renderMap(latestState);
    }

    function assignCard(arucoId, role, plotId, label) {
      if (!selectedSegment) return;
      // Hapus penempatan lama pada ruas terpilih & pindahkan jika arucoId sama sudah ada di ruas lain
      draftPlacements = draftPlacements.filter(p => p.segment !== selectedSegment && Number(p.aruco_id) !== Number(arucoId));
      draftPlacements.push({
        aruco_id: Number(arucoId),
        role: role,
        segment: selectedSegment,
        offset: 0.5,
        plot_id: Number(plotId),
        label: label
      });
      isDirty = true;
      updateSyncPill();
      renderMap(latestState);
    }

    function clearSelectedSlot() {
      if (!selectedSegment) return;
      draftPlacements = draftPlacements.filter(p => p.segment !== selectedSegment);
      isDirty = true;
      updateSyncPill();
      renderMap(latestState);
    }

    function clearAllSlots() {
      draftPlacements = [];
      isDirty = true;
      closeSlotEditor();
      updateSyncPill();
      renderMap(latestState);
      document.getElementById('toast').textContent = 'Draft peta dikosongkan. Klik "Simpan & Sinkronkan ke Robot" untuk menerapkan.';
    }

    function updateSyncPill() {
      const pill = document.getElementById('syncPill');
      const hasHome = draftPlacements.some(p => p.role === 'HOME_BASE');
      if (isDirty) {
        pill.className = 'pill-sync sync-dirty';
        pill.textContent = 'Belum Disimpan (Klik Simpan)';
      } else if (mapLayout && mapLayout.home_configured) {
        pill.className = 'pill-sync sync-ok';
        pill.textContent = `Tersinkron (${(mapLayout.placements || []).length} Kartu)`;
      } else {
        pill.className = 'pill-sync sync-empty';
        pill.textContent = 'Peta Kosong';
      }
      document.getElementById('mapStatusHint').innerHTML = isDirty
        ? '<span style="color:#fde68a;">Ada perubahan belum disimpan! Klik <b>Simpan &amp; Sinkronkan ke Robot</b> agar robot langsung memakai tata letak ini.</span>'
        : (hasHome
            ? '<span style="color:#86efac;">Peta tersimpan &amp; sinkron dengan robot. Klik titik mana saja jika ingin mengubah tata letak.</span>'
            : 'Klik titik <b>+</b> di peta (termasuk 4 ruas tengah) untuk menaruh kartu ArUco, lalu klik <b>Simpan &amp; Sinkronkan ke Robot</b>.');
    }

    async function saveMapToRobot() {
      const btn = document.getElementById('btnSaveMap');
      btn.disabled = true;
      try {
        const res = await fetch('/api/map', {
          method: 'POST',
          headers: {'Content-Type': 'application/json'},
          body: JSON.stringify({
            placements: draftPlacements,
            default_start_heading: draftHeading
          })
        });
        const out = await res.json();
        if (!out.ok) {
          document.getElementById('toast').textContent = 'Gagal simpan peta: ' + (out.error || 'unknown');
          return;
        }
        isDirty = false;
        closeSlotEditor();
        if (out.map_layout) {
          mapLayout = out.map_layout;
          draftPlacements = JSON.parse(JSON.stringify(mapLayout.placements || []));
          draftHeading = (mapLayout.map_info && mapLayout.map_info.default_start_heading) || draftHeading;
        }
        if (out.state) {
          applyState(out.state);
        } else {
          await pollState();
        }
        updateHeadingButtons();
        updateSyncPill();
        document.getElementById('toast').textContent = 'Peta tersimpan & otomatis tersinkron ke robot!';
      } catch (e) {
        document.getElementById('toast').textContent = 'Error koneksi saat simpan peta: ' + e;
      } finally {
        btn.disabled = false;
      }
    }

    function renderMap(st) {
      const svg = document.getElementById('mapSvg');
      const nodes = (mapLayout && mapLayout.nodes) || {};
      const segments = (mapLayout && mapLayout.segments) || {};
      let html = '';

      html += '<text x="180" y="20" text-anchor="middle" fill="#94a3b8" font-size="11" font-weight="700">^ UTARA (ATAS) ^</text>';

      // 4 Petak Sawah Vertikal
      const plots = [
        {x: 68, y: 60, w: 98, h: 195, title: 'PETAK 1', sub: 'Kiri-Atas'},
        {x: 194, y: 60, w: 98, h: 195, title: 'PETAK 2', sub: 'Kanan-Atas'},
        {x: 68, y: 285, w: 98, h: 195, title: 'PETAK 3', sub: 'Kiri-Bawah'},
        {x: 194, y: 285, w: 98, h: 195, title: 'PETAK 4', sub: 'Kanan-Bawah'},
      ];
      for (const p of plots) {
        html += `<rect x="${p.x}" y="${p.y}" width="${p.w}" height="${p.h}" rx="8" fill="#0f291e" stroke="#166534" stroke-width="1.4" opacity="0.85"/>`;
        html += `<text x="${p.x + p.w/2}" y="${p.y + p.h/2 - 6}" text-anchor="middle" fill="#86efac" font-size="11" font-weight="700">${p.title}</text>`;
        html += `<text x="${p.x + p.w/2}" y="${p.y + p.h/2 + 10}" text-anchor="middle" fill="#4ade80" font-size="10">${p.sub}</text>`;
      }

      // Garis jalur utama dari 12 ruas segmen
      for (const [segId, sinfo] of Object.entries(segments)) {
        const na = nodes[String(sinfo.a)];
        const nb = nodes[String(sinfo.b)];
        if (!na || !nb) continue;
        const [x1, y1] = toSvg(na.x, na.y);
        const [x2, y2] = toSvg(nb.x, nb.y);
        const strokeColor = sinfo.is_center ? '#64748b' : '#475569';
        html += `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${strokeColor}" stroke-width="5" stroke-linecap="round"/>`;
      }

      // Highlight rute Dijkstra aktif (jika tidak sedang ubah draft)
      const planned = (!isDirty && st && Array.isArray(st.planned_nodes)) ? st.planned_nodes : [];
      if (planned.length >= 2) {
        for (let i = 0; i < planned.length - 1; i++) {
          const n1 = nodes[String(planned[i])];
          const n2 = nodes[String(planned[i+1])];
          if (!n1 || !n2) continue;
          const [x1, y1] = toSvg(n1.x, n1.y);
          const [x2, y2] = toSvg(n2.x, n2.y);
          html += `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="#38bdf8" stroke-width="6.5" stroke-linecap="round"/>`;
        }
      }

      // Gambar 9 persimpangan grid (10..18)
      for (const [idStr, nd] of Object.entries(nodes)) {
        if (nd.type !== 'INTERSECTION') continue;
        const [cx, cy] = toSvg(nd.x, nd.y);
        html += `<circle cx="${cx}" cy="${cy}" r="11" fill="#1e293b" stroke="#cbd5e1" stroke-width="1.8"/>`;
        html += `<text x="${cx}" y="${cy + 3.5}" text-anchor="middle" fill="#ffffff" font-size="9.5" font-weight="700">${idStr}</text>`;
      }

      // Gambar 12 slot ruas (kosong '+' atau terisi kartu ArUco dari draftPlacements)
      const bySeg = {};
      for (const pl of draftPlacements) {
        bySeg[pl.segment] = pl;
      }

      for (const [segId, sinfo] of Object.entries(segments)) {
        const [cx, cy] = toSvg(sinfo.mid_x, sinfo.mid_y);
        const pl = bySeg[segId];
        const isSel = (selectedSegment === segId);

        if (pl) {
          let fill = '#0284c7';
          let stroke = isSel ? '#38bdf8' : '#ffffff';
          let labelTxt = String(pl.aruco_id);
          if (pl.role === 'HOME_BASE') {
            fill = '#7c3aed';
          } else if (pl.role === 'PLOT_STOP') {
            const isTarget = (!isDirty && st && st.remaining_plots && st.remaining_plots[0] === pl.plot_id);
            fill = isTarget ? '#f59e0b' : '#16a34a';
          }
          html += `<g class="slot-hit" onclick="selectSegment('${segId}')">`;
          if (isSel) {
            html += `<circle cx="${cx}" cy="${cy}" r="19" fill="none" stroke="#38bdf8" stroke-width="2.5" stroke-dasharray="4 2"/>`;
          }
          html += `<circle class="slot-ring" cx="${cx}" cy="${cy}" r="14" fill="${fill}" stroke="${stroke}" stroke-width="2"/>`;
          html += `<text x="${cx}" y="${cy + 4}" text-anchor="middle" fill="#ffffff" font-size="11" font-weight="800">${labelTxt}</text>`;
          html += `</g>`;
        } else {
          const ringStroke = isSel ? '#38bdf8' : (sinfo.is_center ? '#38bdf8' : '#64748b');
          const ringFill = isSel ? '#0c4a6e' : '#0f172a';
          html += `<g class="slot-hit" onclick="selectSegment('${segId}')">`;
          html += `<circle class="slot-ring" cx="${cx}" cy="${cy}" r="12" fill="${ringFill}" stroke="${ringStroke}" stroke-width="1.8" stroke-dasharray="3 2"/>`;
          html += `<text x="${cx}" y="${cy + 4}" text-anchor="middle" fill="${sinfo.is_center ? '#7dd3fc' : '#94a3b8'}" font-size="14" font-weight="700">+</text>`;
          html += `</g>`;
        }
      }

      // Ikon Robot + Panah Arah Hadap (hanya jika robot punya node valid di graf aktif)
      let robotNodeId = (st && st.current_node !== undefined && st.current_node >= 0) ? String(st.current_node) : null;
      let robotHeading = (st && st.current_heading) ? st.current_heading : draftHeading;
      if (isDirty) {
        const homeDraft = draftPlacements.find(p => p.role === 'HOME_BASE');
        if (homeDraft && segments[homeDraft.segment]) {
          const [rx, ry] = toSvg(segments[homeDraft.segment].mid_x, segments[homeDraft.segment].mid_y);
          const ang = headingAngleDeg(draftHeading);
          html += `<g transform="translate(${rx}, ${ry}) rotate(${ang})">
            <circle r="18" fill="none" stroke="#f59e0b" stroke-width="2.5" stroke-dasharray="4 3"/>
            <polygon points="13,0 -8,-8 -4,0 -8,8" fill="#f59e0b" stroke="#0f172a" stroke-width="1.2"/>
          </g>`;
        }
      } else if (robotNodeId && nodes[robotNodeId]) {
        const [rx, ry] = toSvg(nodes[robotNodeId].x, nodes[robotNodeId].y);
        const ang = headingAngleDeg(robotHeading);
        html += `<g transform="translate(${rx}, ${ry}) rotate(${ang})">
          <circle r="19" fill="none" stroke="#ef4444" stroke-width="2.5" opacity="0.9"/>
          <polygon points="14,0 -9,-9 -5,0 -9,9" fill="#ef4444" stroke="#0f172a" stroke-width="1.2"/>
        </g>`;
      }

      svg.innerHTML = html;
    }

    function applyState(st) {
      if (!st) return;
      latestState = st;

      // Sinkronkan layout peta dari robot jika user tidak sedang mengedit draft
      if (!isDirty && st.map_layout) {
        mapLayout = st.map_layout;
        draftPlacements = JSON.parse(JSON.stringify(mapLayout.placements || []));
        draftHeading = (mapLayout.map_info && mapLayout.map_info.default_start_heading) || draftHeading;
        updateHeadingButtons();
        updateSyncPill();
      }

      const badge = document.getElementById('stateBadge');
      badge.textContent = st.fsm_state || 'IDLE';
      badge.className = 'badge st-' + (st.fsm_state || 'IDLE');

      document.getElementById('mVx').textContent = (st.cmd_vel?.vx ?? 0).toFixed(2);
      document.getElementById('mVy').textContent = (st.cmd_vel?.vy ?? 0).toFixed(2);
      document.getElementById('mWz').textContent = (st.cmd_vel?.wz ?? 0).toFixed(2);
      document.getElementById('mAruco').textContent = st.vision?.aruco_id ?? -1;
      document.getElementById('mErr').textContent = (st.vision?.error_x ?? 0).toFixed(2);
      document.getElementById('mFps').textContent = `${(st.vision?.fps ?? 0).toFixed(1)} | ${st.error_code || 'NONE'}`;

      const homeOk = Boolean(st.home_configured);
      const availPlots = Array.isArray(st.available_plots) ? st.available_plots : [];
      document.getElementById('emptyMapWarn').style.display = homeOk ? 'none' : 'block';
      document.getElementById('btnPatrol').disabled = !homeOk || availPlots.length === 0;
      document.getElementById('btnHome').disabled = !homeOk;
      for (const pid of [1, 2, 3, 4]) {
        const b = document.getElementById('btnTray' + pid);
        if (b) b.disabled = !homeOk || !availPlots.includes(pid);
      }

      const routeStr = (st.planned_nodes && st.planned_nodes.length) ? st.planned_nodes.join(' -> ') : '-';
      const posStr = (st.current_node !== undefined && st.current_node >= 0) ? `ID ${st.current_node}` : 'Belum diset';
      const alignTag = st.align_paused ? ' | <b style="color:#f59e0b;">MELURUSKAN POSISI (vx=0)</b>' : '';
      const phaseTag = (st.turn_phase && st.turn_phase !== 'IDLE') ? ` (${st.turn_phase})` : '';
      const retTag = st.returning_home ? ' | <b style="color:#38bdf8;">PULANG KE HOME</b>' : (st.waiting_return_home ? ' | <b style="color:#f59e0b;">JEDA PULANG 3 DETIK</b>' : '');
      document.getElementById('routeInfo').innerHTML =
        `<b>Posisi:</b> ${posStr} (${st.current_heading || '-'}) | <b>Target Tray:</b> ${JSON.stringify(st.remaining_plots || [])}${retTag}${alignTag}<br/>` +
        `<b>Rute Dijkstra:</b> ${routeStr} | <b>Belok Aktif:</b> ${st.turn_action || 'NONE'}${phaseTag} | <b>Re-route:</b> ${st.reroute_count || 0}x`;

      renderMap(st);
    }

    async function pollState() {
      try {
        const res = await fetch('/api/state');
        const st = await res.json();
        applyState(st);
      } catch (e) {}
    }

    async function sendCmd(kind, payload) {
      try {
        const res = await fetch('/api/cmd', {
          method: 'POST',
          headers: {'Content-Type': 'application/json'},
          body: JSON.stringify({kind, payload})
        });
        const out = await res.json();
        if (out.state) {
          applyState(out.state);
        } else {
          await pollState();
        }
        document.getElementById('toast').textContent =
          `Perintah dikirim: ${kind} ${payload.action || ''} (${out.ok ? 'OK' : 'ERR'})`;
      } catch (e) {
        document.getElementById('toast').textContent = 'Gagal kirim perintah: ' + e;
      }
    }

    function sendInspectDone() {
      const pid = latestState?.current_plot || (latestState?.remaining_plots?.[0]) || 1;
      sendCmd('inspect', {action: 'INSPECT_DONE', plot_id: pid, mission_id: latestState?.mission_id || ''});
    }

    updateHeadingButtons();
    updateSyncPill();
    renderMap(null);
    pollState();
    setInterval(pollState, 250);
    setInterval(() => {
      document.getElementById('camFeed').src = '/frame.jpg?t=' + Date.now();
    }, 300);
  </script>
</body>
</html>
"""


class BenchDashboardNode(Node):
    def __init__(self, initial_map_layout: dict, custom_map_path: str):
        super().__init__("bench_map_dashboard")
        self.lock = threading.Lock()
        self.custom_map_path = custom_map_path
        self.state_seq = 0
        self.latest_state = {
            "fsm_state": "IDLE",
            "current_node": initial_map_layout["map_info"]["home_node"] if initial_map_layout.get("home_configured") else -1,
            "current_heading": initial_map_layout["map_info"]["default_start_heading"],
            "planned_nodes": [],
            "remaining_plots": [],
            "home_configured": initial_map_layout.get("home_configured", False),
            "available_plots": initial_map_layout.get("available_plots", []),
            "map_layout": initial_map_layout,
            "cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0},
            "vision": {"line_detected": False, "error_x": 0.0, "aruco_id": -1, "fps": 0.0},
            "error_code": "NONE",
        }
        self.create_subscription(String, "/agv/fsm_debug_json", self._on_debug, 10)
        self.mission_pub = self.create_publisher(MissionCmd, "/agv/mission_cmd", 10)
        self.inspect_pub = self.create_publisher(InspectCmd, "/agv/inspect_cmd", 10)
        self.estop_pub = self.create_publisher(EstopCmd, "/agv/estop_cmd", 10)
        self.map_reload_pub = self.create_publisher(String, "/agv/map_reload_json", 10)

    def _on_debug(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.latest_state = data
                self.state_seq += 1
        except Exception:
            pass

    def get_state(self) -> dict:
        with self.lock:
            return dict(self.latest_state)

    def wait_for_state_update(self, prev_seq: int, expected_fsm_state: str = "", timeout_sec: float = 0.12) -> dict:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            with self.lock:
                if self.state_seq > prev_seq:
                    if not expected_fsm_state or self.latest_state.get("fsm_state") == expected_fsm_state:
                        return dict(self.latest_state)
            time.sleep(0.005)
        return self.get_state()

    def send_command(self, kind: str, payload: dict) -> dict:
        now_ms = int(time.time() * 1000)
        with self.lock:
            prev_seq = self.state_seq

        if kind == "mission":
            m = MissionCmd()
            m.msg_id = f"dash-{now_ms}"
            m.mission_id = payload.get("mission_id", f"bench-{now_ms}")
            m.action = str(payload.get("action", ""))
            m.plots = [int(p) for p in payload.get("plots", [])]
            m.inspect_timeout_sec = int(payload.get("inspect_timeout_sec", 0))
            self.mission_pub.publish(m)
            return {"ok": True, "state": self.wait_for_state_update(prev_seq, timeout_sec=0.12)}

        if kind == "inspect":
            m = InspectCmd()
            m.msg_id = f"dash-{now_ms}"
            m.mission_id = str(payload.get("mission_id", ""))
            m.plot_id = int(payload.get("plot_id", 0))
            m.action = str(payload.get("action", "INSPECT_DONE"))
            m.extend_sec = int(payload.get("extend_sec", 0))
            self.inspect_pub.publish(m)
            return {"ok": True, "state": self.wait_for_state_update(prev_seq, timeout_sec=0.12)}

        if kind == "estop":
            action = str(payload.get("action", "STOP")).upper()
            m = EstopCmd()
            m.msg_id = f"dash-{now_ms}"
            m.action = action
            m.reason = str(payload.get("reason", "dashboard_estop"))
            self.estop_pub.publish(m)
            target_state = "IDLE" if action == "RESET" else "EMERGENCY_STOP"
            return {"ok": True, "state": self.wait_for_state_update(prev_seq, expected_fsm_state=target_state, timeout_sec=0.15)}

        return {"ok": False, "error": "unknown_cmd"}

    def save_and_sync_map(self, placements: list, default_start_heading: str) -> dict:
        ok, err = validate_aruco_placements(placements, DEFAULT_SEGMENTS, DEFAULT_BASE_INTERSECTIONS)
        if not ok:
            return {"ok": False, "error": err}

        map_dict = build_segment_map_dict(
            placements=placements,
            default_start_heading=default_start_heading,
        )
        router = GraphRouter(map_dict)
        ui_layout = router.to_ui_dict()

        # Simpan permanen ke custom_map_2x2.yaml agar tetap teringat setelah restart
        os.makedirs(os.path.dirname(self.custom_map_path), exist_ok=True)
        with open(self.custom_map_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(map_dict, f, sort_keys=False, allow_unicode=True)

        # Hot-reload otomatis ke mission_fsm_node via /agv/map_reload_json
        with self.lock:
            prev_seq = self.state_seq
        msg = String()
        msg.data = json.dumps(map_dict)
        self.map_reload_pub.publish(msg)

        new_state = self.wait_for_state_update(prev_seq, timeout_sec=0.25)
        return {"ok": True, "map_layout": ui_layout, "state": new_state}


def make_handler(ros_node: BenchDashboardNode, html_bytes: bytes, snapshot_path: str):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/" or self.path.startswith("/?"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html_bytes)
            elif self.path.startswith("/api/state"):
                body = json.dumps(ros_node.get_state()).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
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

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                body = json.loads(raw.decode("utf-8"))
            except Exception:
                body = {}

            if self.path == "/api/cmd":
                res = ros_node.send_command(body.get("kind", ""), body.get("payload", {}))
            elif self.path == "/api/map":
                res = ros_node.save_and_sync_map(
                    body.get("placements", []),
                    body.get("default_start_heading", "NORTH"),
                )
            else:
                self.send_response(404)
                self.end_headers()
                return

            resp = json.dumps(res).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(resp)

        def log_message(self, fmt, *args):
            pass

    return Handler


def main():
    parser = argparse.ArgumentParser(description="Live 2x2 Custom ArUco Map Dashboard for myAGV 2023")
    parser.add_argument("--port", type=int, default=8086)
    parser.add_argument("--snapshot", default="/tmp/myagv_vision_debug.jpg")
    parser.add_argument(
        "--map-yaml",
        default=os.path.expanduser("~/myagv_v2_ws/src/myagv_mission_fsm/config/map_2x2.yaml"),
    )
    parser.add_argument(
        "--custom-map",
        default=os.path.expanduser("~/myagv_v2_ws/config_runtime/custom_map_2x2.yaml"),
    )
    args = parser.parse_args()

    active_yaml = args.custom_map if os.path.exists(args.custom_map) else args.map_yaml
    router = GraphRouter.from_yaml_file(active_yaml)
    initial_layout = router.to_ui_dict()
    html_bytes = HTML_PAGE.replace("__INITIAL_MAP_JSON__", json.dumps(initial_layout)).encode("utf-8")

    rclpy.init()
    ros_node = BenchDashboardNode(initial_layout, args.custom_map)
    spin_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
    spin_thread.start()

    server = ThreadingHTTPServer(("0.0.0.0", args.port), make_handler(ros_node, html_bytes, args.snapshot))
    print(f"Live 2x2 Custom Map Dashboard ready at: http://0.0.0.0:{args.port}/ (active_map={active_yaml})", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        ros_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
