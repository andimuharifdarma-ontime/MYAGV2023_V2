import os
import sys

_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from myagv_mission_fsm.fsm_core import FsmConfig, MissionFsmCore, VisionInput
from myagv_mission_fsm.graph_router import GraphRouter, Heading
from test_graph_router import make_vertical_2x2_map_dict


def _make_fsm(**kwargs) -> MissionFsmCore:
    router = GraphRouter(make_vertical_2x2_map_dict())
    defaults = dict(
        turn_completion_mode="TIMED_BENCH_TEST",
        bench_turn_90_sec=1.5,
        aruco_id_cooldown_sec=3.0,
        standalone_inspect_wait_sec=0.0,
        return_home_after_mission=False,
    )
    defaults.update(kwargs)
    cfg = FsmConfig(**defaults)
    return MissionFsmCore(router, cfg)


def test_pid_direction_left_right_and_failsafe_line_loss():
    fsm = _make_fsm()
    st, _ = fsm.handle_mission_cmd("GOTO_PLOTS", plots=[2], mission_id="m1", now_sec=0.0)
    assert st == "ACCEPTED"
    assert fsm.state == "LANE_FOLLOWING"

    # Garis di kiri (error_x = -0.30) -> vy > 0 (strafe kiri) & wz > 0 (putar kiri CCW)
    o_left = fsm.step(VisionInput(error_x=-0.30, line_detected=True), now_sec=0.1)
    assert o_left.vx > 0.0 and o_left.vy > 0.0 and o_left.wz > 0.0

    # Garis di kanan (error_x = +0.30, beberapa frame agar melewati filter EMA) -> vy < 0 & wz < 0
    for k in range(4):
        o_right = fsm.step(VisionInput(error_x=0.30, line_detected=True), now_sec=0.2 + k * 0.05)
    assert o_right.vy < 0.0 and o_right.wz < 0.0

    # Garis hilang > 1.0 detik -> EMERGENCY_STOP (LINE_LOST_TIMEOUT)
    fsm.step(VisionInput(line_detected=False), now_sec=1.0)
    assert fsm.state == "LANE_FOLLOWING"
    o_stop = fsm.step(VisionInput(line_detected=False), now_sec=2.05)
    assert o_stop.fsm_state == "EMERGENCY_STOP"
    assert fsm.error_code == "LINE_LOST_TIMEOUT"
    assert (o_stop.vx, o_stop.vy, o_stop.wz) == (0.0, 0.0, 0.0)


def test_scenario2_and_3_home_to_tray2_with_passthrough_tray4():
    fsm = _make_fsm()
    fsm.handle_mission_cmd("GOTO_PLOTS", plots=[2], mission_id="m-tray2", now_sec=0.0)
    # Rute Dijkstra optimal: 0 -> 17 -> 18 (LEFT 90) -> 4 (PASS-THROUGH!) -> 15 -> 2 (STOP)
    assert fsm.active_route.nodes == [0, 17, 18, 4, 15, 2]

    # 1. Lewati ID 17 -> STRAIGHT (tetap LANE_FOLLOWING)
    o = fsm.step(VisionInput(line_detected=True, aruco_id=17, marker_type="INTERSECTION"), now_sec=1.0)
    assert o.fsm_state == "LANE_FOLLOWING"
    assert fsm.current_node == 17

    # 2. Baca ID 18 -> INTERSECTION_TURN (TURN_LEFT_90 -> wz > 0)
    o = fsm.step(VisionInput(line_detected=True, aruco_id=18, marker_type="INTERSECTION"), now_sec=2.0)
    assert o.fsm_state == "INTERSECTION_TURN"
    o_spin = fsm.step(VisionInput(line_detected=True), now_sec=2.5)
    assert o_spin.wz > 0.0 and o_spin.vx == 0.0

    # Selesai belok 1.5s -> heading jadi NORTH, kembali LANE_FOLLOWING
    o_done = fsm.step(VisionInput(line_detected=True), now_sec=3.6)
    assert o_done.fsm_state == "LANE_FOLLOWING"
    assert fsm.current_heading == Heading.NORTH

    # 3. Baca ID 4 (Tray 4 — BUKAN target!) -> PASS-THROUGH (tidak berhenti salah!)
    o_pass = fsm.step(VisionInput(line_detected=True, aruco_id=4, marker_type="PLOT_STOP"), now_sec=5.0)
    assert o_pass.fsm_state == "LANE_FOLLOWING"
    assert o_pass.arrived_event is None
    assert fsm.current_node == 4

    # 4. Baca ID 2 (Tray 2 — TARGET!) -> STOP_AND_INSPECT + ArrivedEvent mutlak!
    o_arr = fsm.step(VisionInput(line_detected=True, aruco_id=2, marker_type="PLOT_STOP"), now_sec=7.0)
    assert o_arr.fsm_state == "STOP_AND_INSPECT"
    assert (o_arr.vx, o_arr.vy, o_arr.wz) == (0.0, 0.0, 0.0)
    assert o_arr.arrived_event is not None
    assert o_arr.arrived_event.plot_id == 2 and o_arr.arrived_event.aruco_id == 2

    # 5. INSPECT_DONE dengan plot_id salah -> REJECTED; dengan plot_id=2 -> ACCEPTED -> IDLE (COMPLETED)
    st_bad, _ = fsm.handle_inspect_cmd("INSPECT_DONE", plot_id=1, mission_id="m-tray2", now_sec=8.0)
    assert st_bad == "REJECTED"
    assert fsm.state == "STOP_AND_INSPECT"

    st_ok, _ = fsm.handle_inspect_cmd("INSPECT_DONE", plot_id=2, mission_id="m-tray2", now_sec=8.5)
    assert st_ok == "ACCEPTED"
    assert fsm.state == "IDLE"
    assert fsm.mission_status == "COMPLETED"


def test_scenario4_auto_reroute_and_hard_stop_and_estop():
    fsm = _make_fsm()
    fsm.handle_mission_cmd("GOTO_PLOTS", plots=[2], mission_id="m-reroute", now_sec=0.0)

    # Sengaja sodorkan ID 13 (off-route!) -> auto re-route ke [13, 14, 15, 2]
    o = fsm.step(VisionInput(line_detected=True, aruco_id=13, marker_type="INTERSECTION"), now_sec=1.0)
    assert fsm.reroute_count == 1
    assert fsm.active_route.nodes == [13, 14, 15, 2]
    assert o.fsm_state == "LANE_FOLLOWING"

    # Sodorkan ID 49 (HARD_STOP) -> langsung EMERGENCY_STOP
    o_hs = fsm.step(VisionInput(line_detected=True, aruco_id=49, marker_type="HARD_STOP"), now_sec=2.0)
    assert o_hs.fsm_state == "EMERGENCY_STOP"
    assert fsm.error_code == "HARD_STOP_MARKER"

    # Tolak START_PATROL saat EMERGENCY_STOP
    st_rej, reason = fsm.handle_mission_cmd("START_PATROL", now_sec=3.0)
    assert st_rej == "REJECTED" and reason == "in_estop"

    # RESET kembali ke IDLE (diam)
    st_rst, _ = fsm.handle_estop_cmd("RESET")
    assert st_rst == "ACCEPTED" and fsm.state == "IDLE"


def test_inspect_timeout_stays_safely_locked():
    fsm = _make_fsm(control_mode="MQTT_CONTROLLED", default_inspect_timeout_sec=10.0, auto_resume_on_timeout=False)
    fsm.handle_mission_cmd("GOTO_PLOTS", plots=[2], mission_id="m-to", now_sec=0.0)
    fsm.step(VisionInput(line_detected=True, aruco_id=2, marker_type="PLOT_STOP"), now_sec=1.0)
    assert fsm.state == "STOP_AND_INSPECT"

    # Lewati timeout 10s -> wajib TETAP DIAM & error_code = INSPECT_WAIT_TIMEOUT
    o = fsm.step(VisionInput(line_detected=True), now_sec=12.0)
    assert o.fsm_state == "STOP_AND_INSPECT"
    assert (o.vx, o.vy, o.wz) == (0.0, 0.0, 0.0)
    assert fsm.error_code == "INSPECT_WAIT_TIMEOUT"


def test_point2_auto_return_home_and_preempt_to_tray4():
    # Skenario A: Selesai di Tray 2 -> tunggu 3.0s -> otomatis RETURNING_HOME -> sampai Home 0 -> IDLE
    fsm = _make_fsm(return_home_after_mission=True, return_home_delay_sec=3.0)
    fsm.handle_mission_cmd("GOTO_PLOTS", plots=[2], mission_id="m-home", now_sec=0.0)
    fsm.step(VisionInput(line_detected=True, aruco_id=2, marker_type="PLOT_STOP"), now_sec=1.0)
    assert fsm.state == "STOP_AND_INSPECT"

    st, _ = fsm.handle_inspect_cmd("INSPECT_DONE", plot_id=2, mission_id="m-home", now_sec=2.0)
    assert st == "ACCEPTED"
    assert fsm.state == "IDLE" and fsm.mission_status == "WAITING_RETURN_HOME"

    # Pada t=4.0 (baru 2s < 3s) masih diam menunggu perintah susulan
    o_wait = fsm.step(VisionInput(line_detected=True), now_sec=4.0)
    assert o_wait.fsm_state == "IDLE" and (o_wait.vx, o_wait.vy, o_wait.wz) == (0.0, 0.0, 0.0)

    # Pada t=5.1 (> 3s) otomatis masuk RETURNING_HOME menuju Home 0
    o_ret = fsm.step(VisionInput(line_detected=True), now_sec=5.1)
    assert fsm.returning_home is True
    assert fsm.mission_status == "RETURNING_HOME"
    assert fsm.active_goal_node == 0
    assert o_ret.fsm_state in ("LANE_FOLLOWING", "INTERSECTION_TURN")

    # Skenario B: Saat sedang pulang (mis. sudah masuk LANE_FOLLOWING di node 15 hadap SOUTH),
    # tiba-tiba datang perintah GOTO_PLOTS: [4] -> WAJIB langsung ACCEPTED & belok/lurus ke Tray 4!
    fsm.state = "LANE_FOLLOWING"
    fsm.current_node = 15
    fsm.current_heading = Heading.SOUTH
    st_pre, reason_pre = fsm.handle_mission_cmd("GOTO_PLOTS", plots=[4], mission_id="m-tray4", now_sec=10.0)
    assert st_pre == "ACCEPTED" and "preempted_return_home" in reason_pre
    assert fsm.returning_home is False
    assert fsm.active_goal_node == 4
    assert fsm.active_route.nodes == [15, 4]
    assert fsm.state == "LANE_FOLLOWING"

    # Tiba di Tray 4 -> STOP_AND_INSPECT
    o_t4 = fsm.step(VisionInput(line_detected=True, aruco_id=4, marker_type="PLOT_STOP"), now_sec=12.0)
    assert o_t4.fsm_state == "STOP_AND_INSPECT" and o_t4.arrived_event.plot_id == 4

    # Selesai Tray 4 tanpa perintah baru -> tunggu 3s -> pulang ke Home 0 -> baca ID 0 -> IDLE COMPLETED
    fsm.handle_inspect_cmd("INSPECT_DONE", plot_id=4, mission_id="m-tray4", now_sec=13.0)
    fsm.step(VisionInput(line_detected=True), now_sec=16.5)
    assert fsm.returning_home is True and fsm.active_goal_node == 0
    fsm.state = "LANE_FOLLOWING"
    o_home = fsm.step(VisionInput(line_detected=True, aruco_id=0, marker_type="HOME_BASE"), now_sec=25.0)
    assert o_home.fsm_state == "IDLE"
    assert fsm.returning_home is False
    assert fsm.mission_status == "COMPLETED"


def test_mathematical_controller_align_pause_and_4phase_spin180():
    from myagv_mission_fsm.graph_router import Heading, build_segment_map_dict

    md = build_segment_map_dict([
        {"aruco_id": 0, "role": "HOME_BASE", "segment": "S_C_B", "offset": 0.8, "plot_id": 0},
        {"aruco_id": 1, "role": "PLOT_STOP", "segment": "S_C_T", "offset": 0.5, "plot_id": 1},
    ], default_start_heading="NORTH")
    cfg = FsmConfig(
        turn_completion_mode="LINE_REACQUIRE",
        uturn_mode="SPIN_180",
        vx_cruise=0.045,
        turn_wz_speed=0.18,
        uturn_blind_sec=2.2,
        turn_ramp_sec=0.4,
        turn_lock_frames=3,
    )
    fsm = MissionFsmCore(GraphRouter(md), cfg)
    st, _ = fsm.handle_mission_cmd("GOTO_PLOTS", [1], "m-green", now_sec=1.0)
    assert st == "ACCEPTED" and fsm.state == "LANE_FOLLOWING"

    # 1. Deadband: titik hijau tepat di tengah -> vx penuh, vy=0, wz=0
    o_dead = fsm.step(VisionInput(line_detected=True, error_x=0.01, line_angle_error=0.0), 1.05)
    assert abs(o_dead.vy) < 1e-9 and abs(o_dead.wz) < 1e-9 and o_dead.vx > 0.04

    # 2. Titik hijau di kiri + sedikit miring -> tetap maju pelan (tidak spin liar), +vy & +wz lembut
    fsm._reset_line_timers()
    o_corr = fsm.step(VisionInput(line_detected=True, error_x=-0.35, line_angle_error=-0.20), 1.20)
    assert 0.0 < o_corr.vx < cfg.vx_cruise and o_corr.vy > 0.0 and o_corr.wz > 0.0

    # 3. Tiba di Tray 1 -> klik RETURN_HOME -> PRE_CENTER (HANYA vy, wz == 0!)
    fsm.step(VisionInput(line_detected=True, aruco_id=1, marker_type="PLOT_STOP"), 3.0)
    assert fsm.state == "STOP_AND_INSPECT"
    st2, _ = fsm.handle_mission_cmd("RETURN_HOME", now_sec=4.0)
    assert st2 == "ACCEPTED" and fsm.state == "INTERSECTION_TURN" and fsm._turn_phase == "PRE_CENTER"
    o_pre = fsm.step(VisionInput(line_detected=True, error_x=-0.20, line_angle_error=-0.30), 4.05)
    assert o_pre.vx == 0.0 and o_pre.wz == 0.0 and o_pre.vy > 0.0

    # Setelah titik hijau di tengah 2 frame -> masuk SPIN
    fsm.step(VisionInput(line_detected=True, error_x=0.02), 4.10)
    fsm.step(VisionInput(line_detected=True, error_x=0.02), 4.15)
    assert fsm._turn_phase == "SPIN"

    # Fase SPIN: ramp-up trapesium, lepas garis lama
    o_ramp = fsm.step(VisionInput(line_detected=True, error_x=0.0), 4.30)
    assert 0.0 < o_ramp.wz < cfg.turn_wz_speed
    fsm.step(VisionInput(line_detected=False), 5.2)
    assert fsm._turn_saw_line_lost is True

    # Setelah blind_sec (2.2s), garis masuk |err|<=0.45 -> rem 50% (0.09 rad/s)
    o_brake = fsm.step(VisionInput(line_detected=True, error_x=0.30), 6.5)
    assert abs(o_brake.wz - 0.5 * cfg.turn_wz_speed) < 1e-6

    # Kunci murni pada titik hijau (|err|<=0.14 stabil 3 frame) -> POST_SETTLE
    for k in range(3):
        fsm.step(VisionInput(line_detected=True, error_x=0.05), 6.6 + k * 0.05)
    assert fsm._turn_phase == "POST_SETTLE"

    # POST_SETTLE (vx=0, wz=0) -> 2 frame lurus -> LANE_FOLLOWING hadap SOUTH!
    for k in range(2):
        o_set = fsm.step(VisionInput(line_detected=True, error_x=0.02), 6.8 + k * 0.05)
        assert o_set.vx == 0.0 and o_set.wz == 0.0
    assert fsm.state == "LANE_FOLLOWING" and fsm.current_heading == Heading.SOUTH


if __name__ == "__main__":
    test_pid_direction_left_right_and_failsafe_line_loss()
    test_scenario2_and_3_home_to_tray2_with_passthrough_tray4()
    test_scenario4_auto_reroute_and_hard_stop_and_estop()
    test_inspect_timeout_stays_safely_locked()
    test_point2_auto_return_home_and_preempt_to_tray4()
    test_mathematical_controller_align_pause_and_4phase_spin180()
    print("PASS: All mission_fsm_core mathematical & 4-phase tests succeeded!")
