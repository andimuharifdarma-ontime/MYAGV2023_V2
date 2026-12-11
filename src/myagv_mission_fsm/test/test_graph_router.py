import os
import sys

# Ensure package import works both under pytest (Pi 4) and direct python3 run (MacBook)
_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from myagv_mission_fsm.graph_router import (
    GraphRouter,
    Heading,
    TurnAction,
    apply_turn,
    build_segment_map_dict,
    compute_turn_action,
    validate_aruco_placements,
)


def make_vertical_2x2_map_dict() -> dict:
    """Exact mirror of config/map_2x2.yaml so tests run even without PyYAML installed."""
    return {
        "map_info": {
            "orientation": "VERTICAL_PORTRAIT",
            "home_node": 0,
            "default_start_heading": "EAST",
            "turn_90_penalty": 1.5,
            "uturn_180_penalty": 3.5,
        },
        "plot_to_aruco": {1: 1, 2: 2, 3: 3, 4: 4},
        "nodes": {
            0:  {"type": "HOME_BASE", "x": 1.0, "y": 8.0, "neighbors": {"WEST": {"target": 16, "dist": 1.0}, "EAST": {"target": 17, "dist": 1.0}}},
            1:  {"type": "PLOT_STOP", "x": 0.0, "y": 2.0, "neighbors": {"NORTH": {"target": 10, "dist": 2.0}, "SOUTH": {"target": 13, "dist": 2.0}}},
            2:  {"type": "PLOT_STOP", "x": 4.0, "y": 2.0, "neighbors": {"NORTH": {"target": 12, "dist": 2.0}, "SOUTH": {"target": 15, "dist": 2.0}}},
            3:  {"type": "PLOT_STOP", "x": 0.0, "y": 6.0, "neighbors": {"NORTH": {"target": 13, "dist": 2.0}, "SOUTH": {"target": 16, "dist": 2.0}}},
            4:  {"type": "PLOT_STOP", "x": 4.0, "y": 6.0, "neighbors": {"NORTH": {"target": 15, "dist": 2.0}, "SOUTH": {"target": 18, "dist": 2.0}}},
            10: {"type": "INTERSECTION", "x": 0.0, "y": 0.0, "neighbors": {"EAST": {"target": 11, "dist": 2.0}, "SOUTH": {"target": 1, "dist": 2.0}}},
            11: {"type": "INTERSECTION", "x": 2.0, "y": 0.0, "neighbors": {"WEST": {"target": 10, "dist": 2.0}, "EAST": {"target": 12, "dist": 2.0}, "SOUTH": {"target": 14, "dist": 4.0}}},
            12: {"type": "INTERSECTION", "x": 4.0, "y": 0.0, "neighbors": {"WEST": {"target": 11, "dist": 2.0}, "SOUTH": {"target": 2, "dist": 2.0}}},
            13: {"type": "INTERSECTION", "x": 0.0, "y": 4.0, "neighbors": {"NORTH": {"target": 1, "dist": 2.0}, "EAST": {"target": 14, "dist": 2.0}, "SOUTH": {"target": 3, "dist": 2.0}}},
            14: {"type": "INTERSECTION", "x": 2.0, "y": 4.0, "neighbors": {"NORTH": {"target": 11, "dist": 4.0}, "EAST": {"target": 15, "dist": 2.0}, "SOUTH": {"target": 17, "dist": 4.0}, "WEST": {"target": 13, "dist": 2.0}}},
            15: {"type": "INTERSECTION", "x": 4.0, "y": 4.0, "neighbors": {"NORTH": {"target": 2, "dist": 2.0}, "SOUTH": {"target": 4, "dist": 2.0}, "WEST": {"target": 14, "dist": 2.0}}},
            16: {"type": "INTERSECTION", "x": 0.0, "y": 8.0, "neighbors": {"NORTH": {"target": 3, "dist": 2.0}, "EAST": {"target": 0, "dist": 1.0}}},
            17: {"type": "INTERSECTION", "x": 2.0, "y": 8.0, "neighbors": {"NORTH": {"target": 14, "dist": 4.0}, "EAST": {"target": 18, "dist": 2.0}, "WEST": {"target": 0, "dist": 1.0}}},
            18: {"type": "INTERSECTION", "x": 4.0, "y": 8.0, "neighbors": {"NORTH": {"target": 4, "dist": 2.0}, "WEST": {"target": 17, "dist": 2.0}}},
        },
    }


def test_turn_math():
    assert compute_turn_action(Heading.NORTH, Heading.EAST) == TurnAction.TURN_RIGHT_90
    assert compute_turn_action(Heading.NORTH, Heading.WEST) == TurnAction.TURN_LEFT_90
    assert compute_turn_action(Heading.EAST, Heading.WEST) == TurnAction.UTURN_180
    assert apply_turn(Heading.EAST, TurnAction.TURN_LEFT_90) == Heading.NORTH


def test_fastest_route_home_to_tray2_minimizes_turns():
    router = GraphRouter(make_vertical_2x2_map_dict())
    # Dari Home (0) hadap EAST menuju Tray 2 (ID 2):
    # Opsi 0->17->18->4->15->2 = 9.0m + 1 belok (1.5) = 10.5 (LEBIH CEPAT dari 0->17->14->15->2 = 9.0 + 3 belok = 13.5)
    plan = router.shortest_path(0, Heading.EAST, 2)
    assert plan is not None
    assert plan.nodes == [0, 17, 18, 4, 15, 2]
    assert plan.turn_actions[17] == TurnAction.STRAIGHT
    assert plan.turn_actions[18] == TurnAction.TURN_LEFT_90
    assert plan.turn_actions[4] == TurnAction.STRAIGHT
    assert plan.turn_actions[15] == TurnAction.STRAIGHT
    assert abs(plan.total_cost - 10.5) < 1e-6


def test_fastest_route_from_center_cross_to_tray2():
    router = GraphRouter(make_vertical_2x2_map_dict())
    # Dari Simpang-4 Pusat (14) hadap NORTH menuju Tray 2:
    # 14->15->2 = 4.0m + 2 belok (3.0) = 7.0 vs 14->11->12->2 = 8.0m + 2 belok (3.0) = 11.0
    plan = router.shortest_path(14, Heading.NORTH, 2)
    assert plan is not None
    assert plan.nodes == [14, 15, 2]
    assert plan.turn_actions[14] == TurnAction.TURN_RIGHT_90
    assert plan.turn_actions[15] == TurnAction.TURN_LEFT_90


def test_reroute_from_unexpected_node_13_to_tray2():
    router = GraphRouter(make_vertical_2x2_map_dict())
    # Robot nyasar terbaca di Simpang-T Kiri (13) hadap EAST menuju Tray 2:
    # 13->14->15->2 = 6.0m + 1 belok di 15 (1.5) = 7.5
    plan = router.shortest_path(13, Heading.EAST, 2)
    assert plan is not None
    assert plan.nodes == [13, 14, 15, 2]
    assert plan.turn_actions[13] == TurnAction.STRAIGHT
    assert plan.turn_actions[14] == TurnAction.STRAIGHT
    assert plan.turn_actions[15] == TurnAction.TURN_LEFT_90


def test_yaml_file_loads_if_pyyaml_present():
    try:
        import yaml  # noqa: F401
    except ImportError:
        return
    yaml_path = os.path.join(_PKG_ROOT, "config", "map_2x2.yaml")
    router = GraphRouter.from_yaml_file(yaml_path)
    # Default map_2x2.yaml mulai dalam keadaan kosong (hanya 9 persimpangan 10..18, 12 slot ruas kosong)
    assert len(router.nodes) == 9
    assert len(router.segments) == 12
    assert router.home_configured is False
    assert router.available_plots == []


def test_custom_center_corridor_placements_auto_split():
    # Uji tata letak custom di 4 titik koridor tengah (sesuai lingkaran merah user):
    # Home (ID 0) di Tengah-Bawah (14<->17) hadap NORTH, Tray 1..4 di 4 ruas tengah/custom!
    placements = [
        {"aruco_id": 0, "role": "HOME_BASE", "segment": "S_C_B", "offset": 0.75, "plot_id": 0, "label": "Home"},
        {"aruco_id": 1, "role": "PLOT_STOP", "segment": "S_M_L", "offset": 0.5, "plot_id": 1, "label": "Tray 1"},
        {"aruco_id": 2, "role": "PLOT_STOP", "segment": "S_M_R", "offset": 0.5, "plot_id": 2, "label": "Tray 2"},
        {"aruco_id": 3, "role": "PLOT_STOP", "segment": "S_C_T", "offset": 0.5, "plot_id": 3, "label": "Tray 3"},
        {"aruco_id": 4, "role": "PLOT_STOP", "segment": "S_R_B", "offset": 0.5, "plot_id": 4, "label": "Tray 4"},
    ]
    ok, err = validate_aruco_placements(placements)
    assert ok, err

    map_dict = build_segment_map_dict(placements, default_start_heading="NORTH")
    router = GraphRouter(map_dict)
    assert router.home_configured is True
    assert router.available_plots == [1, 2, 3, 4]
    assert len(router.nodes) == 14

    # Dari Home (0) di Tengah-Bawah hadap NORTH menuju Tray 3 di Tengah-Atas (11<->14):
    # Harus lurus penuh: 0 -> 14 -> 3 tanpa belok!
    plan_straight = router.shortest_path(0, Heading.NORTH, 3)
    assert plan_straight is not None
    assert plan_straight.nodes == [0, 14, 3]
    assert plan_straight.turn_actions[14] == TurnAction.STRAIGHT

    # Dari Home (0) hadap NORTH menuju Tray 2 di Tengah-Kanan (14<->15):
    # 0 -> 14 (belok kanan 90) -> 2
    plan_right = router.shortest_path(0, Heading.NORTH, 2)
    assert plan_right is not None
    assert plan_right.nodes == [0, 14, 2]
    assert plan_right.turn_actions[14] == TurnAction.TURN_RIGHT_90

    # Validasi penolakan ID duplikat
    bad_ok, _ = validate_aruco_placements([
        {"aruco_id": 1, "role": "PLOT_STOP", "segment": "S_M_L", "plot_id": 1},
        {"aruco_id": 1, "role": "PLOT_STOP", "segment": "S_M_R", "plot_id": 2},
    ])
    assert bad_ok is False


if __name__ == "__main__":
    test_turn_math()
    test_fastest_route_home_to_tray2_minimizes_turns()
    test_fastest_route_from_center_cross_to_tray2()
    test_reroute_from_unexpected_node_13_to_tray2()
    test_yaml_file_loads_if_pyyaml_present()
    test_custom_center_corridor_placements_auto_split()
    print("PASS: All graph_router Dijkstra tests succeeded!")
