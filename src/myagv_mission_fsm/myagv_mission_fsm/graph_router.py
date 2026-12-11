"""
Graph Shortest-Path Router (Dijkstra dengan penalti belok 90/180 deg)
untuk peta kuadran 2x2 vertikal Smart Screenhouse myAGV 2023.
Mendukung 2 format peta:
  1. Segment-based Custom Layout (`base_intersections` + `segments` + `aruco_placements`)
     -> otomatis memecah ruas (edge splitting) untuk 12 slot koridor termasuk 4 titik jalan tengah!
  2. Legacy explicit `nodes` dict (tetap kompatibel 100% dengan unit test lama).
Pure Python (zero ROS dependency).
"""

from dataclasses import dataclass
from enum import Enum
import heapq
from typing import Dict, List, Optional, Tuple


class Heading(str, Enum):
    NORTH = "NORTH"
    EAST = "EAST"
    SOUTH = "SOUTH"
    WEST = "WEST"


class TurnAction(str, Enum):
    STRAIGHT = "STRAIGHT"
    TURN_LEFT_90 = "TURN_LEFT_90"
    TURN_RIGHT_90 = "TURN_RIGHT_90"
    UTURN_180 = "UTURN_180"


_HEADING_ORDER = [Heading.NORTH, Heading.EAST, Heading.SOUTH, Heading.WEST]
_HEADING_IDX = {h: i for i, h in enumerate(_HEADING_ORDER)}
_OPPOSITE_HEADING = {
    Heading.NORTH: Heading.SOUTH,
    Heading.SOUTH: Heading.NORTH,
    Heading.EAST: Heading.WEST,
    Heading.WEST: Heading.EAST,
}

DEFAULT_BASE_INTERSECTIONS: Dict[int, dict] = {
    10: {"label": "Sudut Kiri-Atas", "x": 0.0, "y": 0.0},
    11: {"label": "Simpang-T Atas", "x": 2.0, "y": 0.0},
    12: {"label": "Sudut Kanan-Atas", "x": 4.0, "y": 0.0},
    13: {"label": "Simpang-T Kiri", "x": 0.0, "y": 4.0},
    14: {"label": "Simpang-4 Pusat", "x": 2.0, "y": 4.0},
    15: {"label": "Simpang-T Kanan", "x": 4.0, "y": 4.0},
    16: {"label": "Sudut Kiri-Bawah", "x": 0.0, "y": 8.0},
    17: {"label": "Simpang-T Bawah", "x": 2.0, "y": 8.0},
    18: {"label": "Sudut Kanan-Bawah", "x": 4.0, "y": 8.0},
}

DEFAULT_SEGMENTS: Dict[str, dict] = {
    "S_T_L": {"a": 10, "b": 11, "dir_ab": "EAST", "dist": 2.0, "label": "Atas-Kiri (10↔11)", "is_center": False},
    "S_T_R": {"a": 11, "b": 12, "dir_ab": "EAST", "dist": 2.0, "label": "Atas-Kanan (11↔12)", "is_center": False},
    "S_M_L": {"a": 13, "b": 14, "dir_ab": "EAST", "dist": 2.0, "label": "Tengah-Kiri (13↔14)", "is_center": True},
    "S_M_R": {"a": 14, "b": 15, "dir_ab": "EAST", "dist": 2.0, "label": "Tengah-Kanan (14↔15)", "is_center": True},
    "S_B_L": {"a": 16, "b": 17, "dir_ab": "EAST", "dist": 2.0, "label": "Bawah-Kiri (16↔17)", "is_center": False},
    "S_B_R": {"a": 17, "b": 18, "dir_ab": "EAST", "dist": 2.0, "label": "Bawah-Kanan (17↔18)", "is_center": False},
    "S_L_T": {"a": 10, "b": 13, "dir_ab": "SOUTH", "dist": 4.0, "label": "Kiri-Atas (10↔13)", "is_center": False},
    "S_C_T": {"a": 11, "b": 14, "dir_ab": "SOUTH", "dist": 4.0, "label": "Tengah-Atas (11↔14)", "is_center": True},
    "S_R_T": {"a": 12, "b": 15, "dir_ab": "SOUTH", "dist": 4.0, "label": "Kanan-Atas (12↔15)", "is_center": False},
    "S_L_B": {"a": 13, "b": 16, "dir_ab": "SOUTH", "dist": 4.0, "label": "Kiri-Bawah (13↔16)", "is_center": False},
    "S_C_B": {"a": 14, "b": 17, "dir_ab": "SOUTH", "dist": 4.0, "label": "Tengah-Bawah (14↔17)", "is_center": True},
    "S_R_B": {"a": 15, "b": 18, "dir_ab": "SOUTH", "dist": 4.0, "label": "Kanan-Bawah (15↔18)", "is_center": False},
}


def compute_turn_action(current: Heading, target: Heading) -> TurnAction:
    diff = (_HEADING_IDX[target] - _HEADING_IDX[current]) % 4
    if diff == 0:
        return TurnAction.STRAIGHT
    if diff == 1:
        return TurnAction.TURN_RIGHT_90
    if diff == 3:
        return TurnAction.TURN_LEFT_90
    return TurnAction.UTURN_180


def apply_turn(current: Heading, action: TurnAction) -> Heading:
    idx = _HEADING_IDX[current]
    if action == TurnAction.TURN_RIGHT_90:
        return _HEADING_ORDER[(idx + 1) % 4]
    if action == TurnAction.TURN_LEFT_90:
        return _HEADING_ORDER[(idx - 1) % 4]
    if action == TurnAction.UTURN_180:
        return _HEADING_ORDER[(idx + 2) % 4]
    return current


def validate_aruco_placements(
    placements: List[dict],
    segments: Optional[Dict[str, dict]] = None,
    base_intersections: Optional[Dict[int, dict]] = None,
) -> Tuple[bool, str]:
    """Validasi daftar penempatan kartu ArUco sebelum disimpan & disinkronkan ke robot."""
    segs = segments or DEFAULT_SEGMENTS
    bases = {int(k) for k in (base_intersections or DEFAULT_BASE_INTERSECTIONS).keys()}
    seen_ids = set()
    seen_plots = set()

    if not isinstance(placements, list):
        return (False, "aruco_placements harus berupa list")

    for entry in placements:
        if not isinstance(entry, dict):
            return (False, "Setiap entri penempatan harus berupa object")
        try:
            aid = int(entry["aruco_id"])
        except (KeyError, TypeError, ValueError):
            return (False, "aruco_id tidak valid")
        if aid < 0 or aid > 48:
            return (False, f"aruco_id {aid} di luar rentang 0..48 (49 khusus HARD_STOP)")
        if aid in bases:
            return (False, f"aruco_id {aid} sudah dipakai persimpangan grid 10..18")
        if aid in seen_ids:
            return (False, f"aruco_id {aid} terpasang ganda di lebih dari satu titik")
        seen_ids.add(aid)

        seg_id = str(entry.get("segment", ""))
        if seg_id not in segs:
            return (False, f"Ruas '{seg_id}' tidak dikenal")

        role = str(entry.get("role", "WAYPOINT")).upper()
        if role not in ("HOME_BASE", "PLOT_STOP", "WAYPOINT"):
            return (False, f"Role '{role}' tidak valid")

        offset = float(entry.get("offset", 0.5))
        if not (0.05 <= offset <= 0.95):
            return (False, f"Offset {offset} harus berada di rentang 0.05..0.95")

        if role == "PLOT_STOP":
            try:
                pid = int(entry.get("plot_id", aid))
            except (TypeError, ValueError):
                return (False, f"plot_id tidak valid untuk aruco_id {aid}")
            if pid < 1 or pid > 4:
                return (False, f"plot_id {pid} harus di rentang 1..4")
            if pid in seen_plots:
                return (False, f"Tray {pid} terpasang ganda")
            seen_plots.add(pid)

    return (True, "ok")


def build_segment_map_dict(
    placements: List[dict],
    default_start_heading: str = "NORTH",
    base_intersections: Optional[Dict[int, dict]] = None,
    segments: Optional[Dict[str, dict]] = None,
    turn_90_penalty: float = 1.5,
    uturn_180_penalty: float = 3.5,
) -> dict:
    """Rakit struktur map_data lengkap dari konfigurasi segmen + penempatan kartu ArUco."""
    bases = {int(k): dict(v) for k, v in (base_intersections or DEFAULT_BASE_INTERSECTIONS).items()}
    segs = {str(k): dict(v) for k, v in (segments or DEFAULT_SEGMENTS).items()}
    return {
        "map_info": {
            "orientation": "VERTICAL_PORTRAIT",
            "home_node": 0,
            "default_start_heading": str(default_start_heading).upper(),
            "turn_90_penalty": float(turn_90_penalty),
            "uturn_180_penalty": float(uturn_180_penalty),
        },
        "base_intersections": bases,
        "segments": segs,
        "aruco_placements": list(placements),
    }


@dataclass(frozen=True)
class RoutePlan:
    nodes: List[int]                      # Urutan ID ArUco dari start ke goal (inklusif)
    exit_headings: Dict[int, Heading]     # Arah keluar dari tiap node sebelum goal
    turn_actions: Dict[int, TurnAction]   # Aksi belok pada tiap node sebelum goal
    total_cost: float                     # Total jarak (m) + penalti belok


class GraphRouter:
    def __init__(self, map_data: dict):
        self.map_data = map_data
        info = map_data.get("map_info", {})
        self.home_node: int = int(info.get("home_node", 0))
        self.default_start_heading: Heading = Heading(str(info.get("default_start_heading", "EAST")).upper())
        self.turn_90_penalty: float = float(info.get("turn_90_penalty", 1.5))
        self.uturn_180_penalty: float = float(info.get("uturn_180_penalty", 3.5))

        self.nodes: Dict[int, dict] = {}
        self.plot_to_aruco: Dict[int, int] = {}
        self.aruco_to_plot: Dict[int, int] = {}
        self.base_intersections: Dict[int, dict] = {}
        self.segments: Dict[str, dict] = {}
        self.placements: List[dict] = []

        if "segments" in map_data:
            self._build_from_segments(map_data)
        else:
            self._build_from_explicit_nodes(map_data)

        self.home_configured: bool = (
            self.home_node in self.nodes and self.nodes[self.home_node].get("type") == "HOME_BASE"
        )
        self.available_plots: List[int] = sorted(self.plot_to_aruco.keys())

    def _build_from_explicit_nodes(self, map_data: dict) -> None:
        self.base_intersections = {int(k): dict(v) for k, v in DEFAULT_BASE_INTERSECTIONS.items()}
        self.segments = {str(k): dict(v) for k, v in DEFAULT_SEGMENTS.items()}
        self.plot_to_aruco = {
            int(k): int(v) for k, v in map_data.get("plot_to_aruco", {1: 1, 2: 2, 3: 3, 4: 4}).items()
        }
        self.aruco_to_plot = {v: k for k, v in self.plot_to_aruco.items()}

        for raw_id, ndata in map_data.get("nodes", {}).items():
            nid = int(raw_id)
            neighbors: Dict[Heading, Tuple[int, float]] = {}
            for h_str, edge in ndata.get("neighbors", {}).items():
                neighbors[Heading(h_str)] = (int(edge["target"]), float(edge["dist"]))
            self.nodes[nid] = {
                "id": nid,
                "type": ndata.get("type", "INTERSECTION"),
                "label": ndata.get("label", f"ID {nid}"),
                "x": float(ndata.get("x", 0.0)),
                "y": float(ndata.get("y", 0.0)),
                "neighbors": neighbors,
            }

    def _build_from_segments(self, map_data: dict) -> None:
        raw_bases = map_data.get("base_intersections", DEFAULT_BASE_INTERSECTIONS)
        raw_segs = map_data.get("segments", DEFAULT_SEGMENTS)
        raw_placements = map_data.get("aruco_placements", []) or []

        self.base_intersections = {
            int(k): {
                "label": str(v.get("label", f"Simpang {k}")),
                "x": float(v.get("x", 0.0)),
                "y": float(v.get("y", 0.0)),
            }
            for k, v in raw_bases.items()
        }
        self.segments = {
            str(k): {
                "a": int(v["a"]),
                "b": int(v["b"]),
                "dir_ab": str(v["dir_ab"]).upper(),
                "dist": float(v.get("dist", 2.0)),
                "label": str(v.get("label", k)),
                "is_center": bool(v.get("is_center", False)),
            }
            for k, v in raw_segs.items()
        }

        ok, err = validate_aruco_placements(raw_placements, self.segments, self.base_intersections)
        if not ok:
            raise ValueError(f"Konfigurasi aruco_placements tidak valid: {err}")

        # 1. Buat seluruh simpul persimpangan grid 10..18
        for nid, binfo in self.base_intersections.items():
            self.nodes[nid] = {
                "id": nid,
                "type": "INTERSECTION",
                "label": binfo["label"],
                "x": binfo["x"],
                "y": binfo["y"],
                "neighbors": {},
            }

        # 2. Kelompokkan penempatan ArUco per ruas segmen
        by_segment: Dict[str, List[dict]] = {seg_id: [] for seg_id in self.segments}
        self.placements = []
        for entry in raw_placements:
            aid = int(entry["aruco_id"])
            role = str(entry.get("role", "WAYPOINT")).upper()
            seg_id = str(entry["segment"])
            offset = float(entry.get("offset", 0.5))
            plot_id = int(entry.get("plot_id", aid)) if role == "PLOT_STOP" else 0
            default_label = (
                "Home (ID 0)"
                if role == "HOME_BASE"
                else (f"Tray {plot_id}" if role == "PLOT_STOP" else f"Titik {aid}")
            )
            norm_entry = {
                "aruco_id": aid,
                "role": role,
                "segment": seg_id,
                "offset": round(offset, 3),
                "plot_id": plot_id,
                "label": str(entry.get("label", default_label)),
            }
            self.placements.append(norm_entry)
            by_segment[seg_id].append(norm_entry)

            if role == "HOME_BASE":
                self.home_node = aid
            elif role == "PLOT_STOP":
                self.plot_to_aruco[plot_id] = aid
                self.aruco_to_plot[aid] = plot_id

        # 3. Auto-split setiap ruas (edge splitting) agar graf N/S/E/W selalu simetris & akurat
        for seg_id, sinfo in self.segments.items():
            a_id = sinfo["a"]
            b_id = sinfo["b"]
            dir_ab = Heading(sinfo["dir_ab"])
            dir_ba = _OPPOSITE_HEADING[dir_ab]
            total_dist = sinfo["dist"]
            ax, ay = self.nodes[a_id]["x"], self.nodes[a_id]["y"]
            bx, by = self.nodes[b_id]["x"], self.nodes[b_id]["y"]

            seg_items = sorted(by_segment[seg_id], key=lambda item: item["offset"])
            chain: List[Tuple[int, float]] = [(a_id, 0.0)]
            for item in seg_items:
                aid = item["aruco_id"]
                off = item["offset"]
                nx = round(ax + (bx - ax) * off, 4)
                ny = round(ay + (by - ay) * off, 4)
                self.nodes[aid] = {
                    "id": aid,
                    "type": item["role"],
                    "label": item["label"],
                    "plot_id": item["plot_id"],
                    "segment": seg_id,
                    "offset": off,
                    "x": nx,
                    "y": ny,
                    "neighbors": {},
                }
                chain.append((aid, off))
            chain.append((b_id, 1.0))

            for idx in range(len(chain) - 1):
                u_id, u_off = chain[idx]
                v_id, v_off = chain[idx + 1]
                edge_dist = max(0.1, round(total_dist * (v_off - u_off), 4))
                self.nodes[u_id]["neighbors"][dir_ab] = (v_id, edge_dist)
                self.nodes[v_id]["neighbors"][dir_ba] = (u_id, edge_dist)

    @classmethod
    def from_yaml_file(cls, path: str) -> "GraphRouter":
        import yaml  # local import so unit tests using dicts work without PyYAML
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)
        return cls(data)

    def to_ui_dict(self) -> dict:
        """Serialisasi layout graf aktif untuk render peta SVG 2x2 & Editor Custom di Dashboard."""
        nodes_out = {}
        for nid, ndata in self.nodes.items():
            nodes_out[str(nid)] = {
                "id": nid,
                "type": ndata["type"],
                "label": ndata["label"],
                "plot_id": int(ndata.get("plot_id", self.aruco_to_plot.get(nid, 0))),
                "segment": ndata.get("segment", ""),
                "offset": ndata.get("offset", 0.5),
                "x": ndata["x"],
                "y": ndata["y"],
                "neighbors": {
                    h.value: {"target": tgt, "dist": dist}
                    for h, (tgt, dist) in ndata["neighbors"].items()
                },
            }

        segments_out = {}
        for seg_id, sinfo in self.segments.items():
            a_node = self.nodes.get(sinfo["a"])
            b_node = self.nodes.get(sinfo["b"])
            mid_x = round((a_node["x"] + b_node["x"]) * 0.5, 4) if a_node and b_node else 0.0
            mid_y = round((a_node["y"] + b_node["y"]) * 0.5, 4) if a_node and b_node else 0.0
            segments_out[seg_id] = {
                **sinfo,
                "mid_x": mid_x,
                "mid_y": mid_y,
            }

        return {
            "map_info": {
                "orientation": "VERTICAL_PORTRAIT",
                "home_node": self.home_node,
                "default_start_heading": self.default_start_heading.value,
                "turn_90_penalty": self.turn_90_penalty,
                "uturn_180_penalty": self.uturn_180_penalty,
            },
            "home_configured": self.home_configured,
            "available_plots": list(self.available_plots),
            "plot_to_aruco": {str(k): v for k, v in self.plot_to_aruco.items()},
            "segments": segments_out,
            "placements": list(self.placements),
            "nodes": nodes_out,
        }

    def has_node(self, node_id: int) -> bool:
        return node_id in self.nodes

    def plot_node_id(self, plot_id: int) -> int:
        if plot_id not in self.plot_to_aruco:
            raise ValueError(f"Unknown plot_id={plot_id}")
        return self.plot_to_aruco[plot_id]

    def _turn_cost(self, action: TurnAction) -> float:
        if action == TurnAction.STRAIGHT:
            return 0.0
        if action in (TurnAction.TURN_LEFT_90, TurnAction.TURN_RIGHT_90):
            return self.turn_90_penalty
        return self.uturn_180_penalty

    def shortest_path(self, start_node: int, start_heading: Heading, goal_node: int) -> Optional[RoutePlan]:
        """Hitung rute tercepat Dijkstra pada ruang state (node_id, heading)."""
        if start_node not in self.nodes or goal_node not in self.nodes:
            return None
        if start_node == goal_node:
            return RoutePlan(nodes=[start_node], exit_headings={}, turn_actions={}, total_cost=0.0)

        pq: List[Tuple[float, int, int, Heading]] = [(0.0, 0, start_node, start_heading)]
        best_cost: Dict[Tuple[int, Heading], float] = {(start_node, start_heading): 0.0}
        parent: Dict[Tuple[int, Heading], Tuple[int, Heading, TurnAction, Heading]] = {}
        counter = 0
        goal_state: Optional[Tuple[int, Heading]] = None

        while pq:
            cost, _, curr_node, curr_heading = heapq.heappop(pq)
            if cost > best_cost.get((curr_node, curr_heading), float("inf")) + 1e-9:
                continue
            if curr_node == goal_node:
                goal_state = (curr_node, curr_heading)
                break

            for exit_heading, (next_node, dist) in self.nodes[curr_node]["neighbors"].items():
                action = compute_turn_action(curr_heading, exit_heading)
                step_cost = dist + self._turn_cost(action)
                new_cost = cost + step_cost
                next_state = (next_node, exit_heading)
                if new_cost + 1e-9 < best_cost.get(next_state, float("inf")):
                    best_cost[next_state] = new_cost
                    parent[next_state] = (curr_node, curr_heading, action, exit_heading)
                    counter += 1
                    heapq.heappush(pq, (new_cost, counter, next_node, exit_heading))

        if goal_state is None:
            return None

        rev_nodes = [goal_state[0]]
        exit_headings: Dict[int, Heading] = {}
        turn_actions: Dict[int, TurnAction] = {}
        state = goal_state
        while state in parent:
            prev_node, prev_heading, action, exit_heading = parent[state]
            rev_nodes.append(prev_node)
            exit_headings[prev_node] = exit_heading
            turn_actions[prev_node] = action
            state = (prev_node, prev_heading)

        rev_nodes.reverse()
        return RoutePlan(
            nodes=rev_nodes,
            exit_headings=exit_headings,
            turn_actions=turn_actions,
            total_cost=round(best_cost[goal_state], 4),
        )
