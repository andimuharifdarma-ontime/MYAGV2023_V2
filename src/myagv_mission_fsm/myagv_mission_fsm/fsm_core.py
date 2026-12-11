"""
Inti Finite State Machine (FSM) + PID Line Following + Dijkstra Auto Re-Route
untuk myAGV 2023 Smart Screenhouse V.2.0.
Pure Python (zero ROS dependency) agar seluruh skenario & edge case dapat diuji deterministik.
"""

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple

from myagv_mission_fsm.graph_router import GraphRouter, Heading, RoutePlan, TurnAction, apply_turn, compute_turn_action


@dataclass
class FsmConfig:
    control_mode: str = "STANDALONE"        # "STANDALONE" atau "MQTT_CONTROLLED"
    vx_cruise: float = 0.12
    vy_max: float = 0.15
    wz_max: float = 0.55

    kp_vy: float = 0.08
    kd_vy: float = 0.012
    kp_wz: float = 0.20
    kd_wz: float = 0.025
    kp_tilt: float = 0.18

    # Filter EMA lembut untuk error_x & deadband kecil
    ema_alpha: float = 0.45
    deadband_err_x: float = 0.025
    deadband_theta: float = 0.04

    line_lost_timeout_sec: float = 1.0
    enable_critical_deviation_stop: bool = True

    # Mode putar balik 180 deg: "SPIN_180" pelan mengunci titik hijau
    uturn_mode: str = "SPIN_180"

    turn_completion_mode: str = "TIMED_BENCH_TEST"  # "TIMED_BENCH_TEST" atau "LINE_REACQUIRE"
    turn_offset_sec: float = 0.90
    turn_blind_sec: float = 1.00
    uturn_blind_sec: float = 2.20
    turn_ramp_sec: float = 0.40
    turn_lock_err_x: float = 0.14
    turn_lock_frames: int = 3
    pre_center_max_sec: float = 0.80
    post_settle_max_sec: float = 0.50
    settle_err_x: float = 0.10
    bench_turn_90_sec: float = 1.50
    bench_uturn_180_sec: float = 2.80
    turn_wz_speed: float = 0.18
    turn_reacquire_error_thresh: float = 0.25
    turn_timeout_sec: float = 22.0

    aruco_id_cooldown_sec: float = 3.0
    standalone_inspect_wait_sec: float = 0.0
    default_inspect_timeout_sec: float = 60.0
    auto_resume_on_timeout: bool = False
    return_home_after_mission: bool = True
    return_home_delay_sec: float = 3.0


@dataclass
class VisionInput:
    error_x: float = 0.0
    line_angle_error: float = 0.0
    line_detected: bool = False
    critical_deviation: bool = False
    aruco_id: int = -1
    marker_type: str = "NONE"
    aruco_center_y: float = 0.5
    vision_fps: float = 0.0


@dataclass
class ArrivedNotification:
    mission_id: str
    plot_id: int
    aruco_id: int


@dataclass
class StepOutput:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    fsm_state: str = "IDLE"
    state_changed: bool = False
    arrived_event: Optional[ArrivedNotification] = None


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


class MissionFsmCore:
    def __init__(self, router: GraphRouter, config: Optional[FsmConfig] = None):
        self.router = router
        self.cfg = config or FsmConfig()

        self.state: str = "IDLE"
        self.mission_id: str = ""
        self.mission_status: str = "IDLE"
        self.error_code: str = "NONE"

        # Lokasi & orientasi logis robot pada peta 2x2 vertikal
        self.current_node: int = router.home_node if router.home_configured else -1
        self.current_heading: Heading = router.default_start_heading
        self.last_aruco_id: int = self.current_node
        self.last_marker_type: str = "HOME_BASE" if router.home_configured else "NONE"

        # Antrean target petak/tray (1..4) dan rencana Dijkstra aktif
        self.target_plots: List[int] = []
        self.current_plot: int = 0
        self.active_goal_node: Optional[int] = None
        self.active_route: Optional[RoutePlan] = None
        self.reroute_count: int = 0
        self.returning_home: bool = False
        self.travel_reverse: bool = False
        self._return_home_wait_until: Optional[float] = None

        # Cooldown per-ID ArUco
        self._id_cooldown_until: Dict[int, float] = {}

        # PID & EMA state
        self._ema_initialized: bool = False
        self._ema_err_x: float = 0.0
        self._ema_theta: float = 0.0
        self._prev_error_x: float = 0.0
        self._prev_theta: float = 0.0
        self._align_paused: bool = False
        self._prev_step_time: Optional[float] = None
        self._line_lost_since: Optional[float] = None

        # Turn state (4 fase aman: PRE_CENTER / OFFSET -> SPIN -> POST_SETTLE)
        self._turn_action: TurnAction = TurnAction.STRAIGHT
        self._turn_target_heading: Heading = self.current_heading
        self._turn_start_time: float = 0.0
        self._turn_phase: str = "IDLE"  # "PRE_CENTER", "OFFSET", "SPIN", "POST_SETTLE"
        self._turn_saw_line_lost: bool = False
        self._turn_lock_streak: int = 0
        self._settle_streak: int = 0

        # Inspect state
        self._inspect_start_time: float = 0.0
        self._inspect_timeout_sec: float = self.cfg.default_inspect_timeout_sec
        self._inspect_timed_out: bool = False

        # Last command velocity & vision for dashboard telemetry
        self.last_cmd: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.last_vision: VisionInput = VisionInput()

    def _set_state(self, new_state: str) -> bool:
        if new_state != self.state:
            self.state = new_state
            return True
        return False

    def reload_router(self, new_router: GraphRouter) -> Tuple[bool, str]:
        """Hot-reload graf peta custom dari Dashboard/YAML saat robot IDLE atau EMERGENCY_STOP."""
        if self.state not in ("IDLE", "EMERGENCY_STOP"):
            return (False, "cannot_reload_while_moving")
        self.router = new_router
        self.target_plots.clear()
        self.current_plot = 0
        self.active_goal_node = None
        self.active_route = None
        self.returning_home = False
        self.travel_reverse = False
        self._return_home_wait_until = None
        self._id_cooldown_until.clear()
        self._reset_line_timers()
        self.current_node = new_router.home_node if new_router.home_configured else -1
        self.current_heading = new_router.default_start_heading
        self.last_aruco_id = self.current_node
        self.last_marker_type = "HOME_BASE" if new_router.home_configured else "NONE"
        if self.state == "IDLE":
            self.mission_status = "IDLE"
            self.error_code = "NONE"
        return (True, "map_reloaded")

    def _travel_heading(self) -> Heading:
        if self.travel_reverse:
            return apply_turn(self.current_heading, TurnAction.UTURN_180)
        return self.current_heading

    def _plan_to_next_target(self) -> bool:
        if self.target_plots:
            next_plot = self.target_plots[0]
            goal_node = self.router.plot_node_id(next_plot)
        elif self.cfg.return_home_after_mission and self.router.home_configured and self.current_node != self.router.home_node:
            goal_node = self.router.home_node
        else:
            self.active_goal_node = None
            self.active_route = None
            return False

        plan = self.router.shortest_path(self.current_node, self._travel_heading(), goal_node)
        if plan is None:
            self.active_goal_node = None
            self.active_route = None
            return False
        self.active_goal_node = goal_node
        self.active_route = plan
        return True

    def _execute_turn_or_reverse(
        self,
        action: TurnAction,
        next_heading: Heading,
        now_sec: float,
        skip_offset: bool = False,
    ) -> None:
        if action == TurnAction.STRAIGHT:
            self._set_state("LANE_FOLLOWING")
            return
        if action == TurnAction.UTURN_180 and self.cfg.uturn_mode == "REVERSE_NO_UTURN":
            # Anti-jatuh di jalur paving block sempit: mundur lurus mengikuti garis tanpa putar 180 deg!
            self.travel_reverse = not self.travel_reverse
            self._plan_to_next_target()
            self._set_state("LANE_FOLLOWING")
            self._reset_line_timers()
            return
        # Jika sedang mundur lalu ketemu belok 90 deg di persimpangan, keluar dari reverse & hitung belok dari hadap fisik
        real_action = action
        if self.travel_reverse:
            self.travel_reverse = False
            real_action = compute_turn_action(self.current_heading, next_heading)
            if real_action == TurnAction.STRAIGHT:
                self._plan_to_next_target()
                self._set_state("LANE_FOLLOWING")
                return
        self._enter_intersection_turn(real_action, next_heading, now_sec, skip_offset=skip_offset)

    def _reset_line_timers(self) -> None:
        self._line_lost_since = None
        self._ema_initialized = False
        self._ema_err_x = 0.0
        self._ema_theta = 0.0
        self._prev_error_x = 0.0
        self._prev_theta = 0.0
        self._align_paused = False

    def _update_ema(self, raw_err_x: float, raw_theta: float, dt: float) -> Tuple[float, float, float, float]:
        """Filter Low-Pass EMA anti-noise celah bata + turunan halus."""
        alpha = _clamp(self.cfg.ema_alpha, 0.05, 1.0)
        if not self._ema_initialized:
            self._ema_err_x = raw_err_x
            self._ema_theta = raw_theta
            self._prev_error_x = raw_err_x
            self._prev_theta = raw_theta
            self._ema_initialized = True
            return (self._ema_err_x, 0.0, self._ema_theta, 0.0)

        prev_e = self._ema_err_x
        prev_t = self._ema_theta
        self._ema_err_x = alpha * raw_err_x + (1.0 - alpha) * prev_e
        self._ema_theta = alpha * raw_theta + (1.0 - alpha) * prev_t
        de_dt = (self._ema_err_x - prev_e) / dt
        dt_dt = (self._ema_theta - prev_t) / dt
        self._prev_error_x = self._ema_err_x
        self._prev_theta = self._ema_theta
        return (self._ema_err_x, de_dt, self._ema_theta, dt_dt)

    def _compute_green_dot_control(
        self,
        hat_e: float,
        de_dt: float,
        hat_t: float,
    ) -> Tuple[float, float]:
        """
        Kontroler utama berbasis titik hijau (error_x) + bantuan pelurus kemiringan aman (kp_tilt).
        - error_x < 0 (titik hijau di kiri) -> +vy (geser kiri) & +wz (putar kiri lembut)
        - hat_t   < 0 (garis panjang miring kiri-atas, tanpa ArUco) -> tambah +wz lembut
        """
        if abs(hat_e) < self.cfg.deadband_err_x and abs(hat_t) < self.cfg.deadband_theta:
            return (0.0, 0.0)

        vy = _clamp(-(self.cfg.kp_vy * hat_e + self.cfg.kd_vy * de_dt), -self.cfg.vy_max, self.cfg.vy_max)
        tilt_term = self.cfg.kp_tilt * hat_t if abs(hat_t) >= self.cfg.deadband_theta else 0.0
        wz = _clamp(
            -(self.cfg.kp_wz * hat_e + self.cfg.kd_wz * de_dt + tilt_term),
            -self.cfg.wz_max,
            self.cfg.wz_max,
        )
        return (vy, wz)

    # ------------------------------------------------------------------
    # Command Handlers (selaras 100% dengan Matriks Validasi PRD Fase 2)
    # ------------------------------------------------------------------
    def handle_mission_cmd(
        self,
        action: str,
        plots: Optional[List[int]] = None,
        mission_id: str = "",
        inspect_timeout_sec: int = 0,
        now_sec: float = 0.0,
    ) -> Tuple[str, str]:
        if action in ("START_PATROL", "GOTO_PLOTS"):
            # Izinkan dari IDLE (termasuk saat jeda 3s sebelum pulang) ATAU saat RETURNING_HOME di jalur lurus
            can_preempt_home = self.returning_home and self.state == "LANE_FOLLOWING"
            if self.state != "IDLE" and not can_preempt_home:
                if self.state == "EMERGENCY_STOP":
                    reason = "in_estop"
                elif self.returning_home and self.state == "INTERSECTION_TURN":
                    reason = "in_turn_retry"
                else:
                    reason = "robot_busy"
                return ("REJECTED", reason)

            if not self.router.home_configured and self.current_node not in self.router.nodes:
                return ("REJECTED", "map_not_configured")

            if action == "START_PATROL":
                chosen = list(self.router.available_plots)
                if not chosen:
                    return ("REJECTED", "no_plots_configured")
            else:
                chosen = [int(p) for p in (plots or [])]
                if not chosen or any(p not in self.router.plot_to_aruco for p in chosen):
                    return ("REJECTED", "invalid_plots")

            was_returning = self.returning_home
            self.returning_home = False
            self._return_home_wait_until = None
            self.mission_id = mission_id or f"mission-{int(now_sec)}"
            self.target_plots = list(chosen)
            self.current_plot = 0
            self.error_code = "NONE"
            self.mission_status = "RUNNING"
            self._inspect_timeout_sec = (
                float(inspect_timeout_sec) if inspect_timeout_sec > 0 else self.cfg.default_inspect_timeout_sec
            )
            if not was_returning:
                self._id_cooldown_until.clear()
            self._reset_line_timers()

            if not self._plan_to_next_target():
                self.mission_status = "FAULT"
                return ("REJECTED", "route_not_found")

            # Cek apakah robot sudah berada tepat di node target pertama
            if self.active_route and len(self.active_route.nodes) == 1 and self.target_plots:
                self._enter_stop_and_inspect(self.target_plots[0], now_sec)
                return ("ACCEPTED", "already_at_target_plot")

            # Jika perlu belok atau mundur langsung dari posisi awal sebelum berjalan
            if self.active_route and self.current_node in self.active_route.turn_actions:
                init_action = self.active_route.turn_actions[self.current_node]
                if init_action != TurnAction.STRAIGHT:
                    self._execute_turn_or_reverse(
                        init_action, self.active_route.exit_headings[self.current_node], now_sec, skip_offset=True
                    )
                    return ("ACCEPTED", "preempted_return_home_turning" if was_returning else "mission_started_with_initial_turn")

            self._set_state("LANE_FOLLOWING")
            return ("ACCEPTED", "preempted_return_home" if was_returning else "mission_started")

        if action == "RETURN_HOME":
            if self.state == "EMERGENCY_STOP":
                return ("REJECTED", "in_estop")
            if self.state not in ("IDLE", "STOP_AND_INSPECT", "PAUSED"):
                return ("REJECTED", "robot_busy")
            if not self.router.home_configured:
                return ("REJECTED", "home_not_configured")
            self.target_plots.clear()
            self.current_plot = 0
            self.error_code = "NONE"
            self._inspect_timed_out = False
            if self.current_node == self.router.home_node:
                self.returning_home = False
                self._return_home_wait_until = None
                self.mission_status = "COMPLETED"
                self._set_state("IDLE")
                return ("ACCEPTED", "already_at_home")
            self._start_return_home_now(now_sec)
            return ("ACCEPTED", "returning_home_started")

        if action == "PAUSE":
            if self.state != "LANE_FOLLOWING":
                return ("REJECTED", "pause_only_in_lane_following")
            self._set_state("PAUSED")
            self.mission_status = "PAUSED"
            self._reset_line_timers()
            return ("ACCEPTED", "mission_paused")

        if action == "RESUME":
            if self.state != "PAUSED":
                return ("REJECTED", "not_paused")
            self._set_state("LANE_FOLLOWING")
            self.mission_status = "RUNNING"
            self._reset_line_timers()
            return ("ACCEPTED", "mission_resumed")

        if action == "CANCEL_MISSION":
            if self.state not in ("LANE_FOLLOWING", "PAUSED", "STOP_AND_INSPECT", "INTERSECTION_TURN") and self._return_home_wait_until is None:
                return ("REJECTED", "no_active_mission")
            self.target_plots.clear()
            self.active_goal_node = None
            self.active_route = None
            self.current_plot = 0
            self.returning_home = False
            self.travel_reverse = False
            self._return_home_wait_until = None
            self.mission_status = "CANCELLED"
            self.error_code = "NONE"
            self._set_state("IDLE")
            self._reset_line_timers()
            return ("ACCEPTED", "mission_cancelled")

        return ("REJECTED", f"unknown_action:{action}")

    def handle_inspect_cmd(
        self,
        action: str,
        plot_id: int,
        mission_id: str = "",
        extend_sec: int = 0,
        now_sec: float = 0.0,
    ) -> Tuple[str, str]:
        if self.state != "STOP_AND_INSPECT":
            return ("REJECTED", "not_in_stop_and_inspect")
        if int(plot_id) != self.current_plot:
            return ("REJECTED", "plot_id_mismatch")
        if mission_id and self.mission_id and mission_id != self.mission_id:
            return ("REJECTED", "mission_id_mismatch")

        if action == "INSPECT_EXTEND":
            add_s = max(5.0, min(300.0, float(extend_sec or 30)))
            self._inspect_timeout_sec += add_s
            self._inspect_timed_out = False
            if self.error_code == "INSPECT_WAIT_TIMEOUT":
                self.error_code = "NONE"
            return ("ACCEPTED", "inspect_extended")

        if action == "INSPECT_ABORT":
            self.target_plots.clear()
            self.active_goal_node = None
            self.active_route = None
            self.current_plot = 0
            self.mission_status = "CANCELLED"
            self._set_state("IDLE")
            return ("ACCEPTED", "inspect_aborted")

        if action == "INSPECT_DONE":
            self._finish_current_inspection(now_sec)
            return ("ACCEPTED", "inspect_done_resuming")

        return ("REJECTED", f"unknown_inspect_action:{action}")

    def handle_estop_cmd(self, action: str, reason: str = "") -> Tuple[str, str]:
        if action == "STOP":
            self.returning_home = False
            self.travel_reverse = False
            self._return_home_wait_until = None
            self.error_code = reason if reason in (
                "REMOTE_ESTOP", "OBSTACLE_STOP", "MQTT_DISCONNECTED_STOP", "HARD_STOP_MARKER"
            ) else "REMOTE_ESTOP"
            self.mission_status = "FAULT"
            self._set_state("EMERGENCY_STOP")
            self._reset_line_timers()
            return ("ACCEPTED", "estop_activated")

        if action == "RESET":
            if self.state != "EMERGENCY_STOP":
                return ("REJECTED", "not_in_estop")
            self.target_plots.clear()
            self.active_goal_node = None
            self.active_route = None
            self.current_plot = 0
            self.returning_home = False
            self.travel_reverse = False
            self._return_home_wait_until = None
            self.error_code = "NONE"
            self.mission_status = "IDLE"
            self._set_state("IDLE")
            self._reset_line_timers()
            return ("ACCEPTED", "estop_reset_to_idle")

        return ("REJECTED", f"unknown_estop_action:{action}")

    # ------------------------------------------------------------------
    # Internal Transitions
    # ------------------------------------------------------------------
    def _enter_stop_and_inspect(self, plot_id: int, now_sec: float) -> ArrivedNotification:
        aruco_id = self.router.plot_node_id(plot_id)
        self.current_node = aruco_id
        self.current_plot = plot_id
        self.travel_reverse = False
        self._inspect_start_time = now_sec
        self._inspect_timed_out = False
        self._id_cooldown_until[aruco_id] = now_sec + self.cfg.aruco_id_cooldown_sec
        self._set_state("STOP_AND_INSPECT")
        self._reset_line_timers()
        return ArrivedNotification(mission_id=self.mission_id, plot_id=plot_id, aruco_id=aruco_id)

    def _start_return_home_now(self, now_sec: float) -> None:
        self._return_home_wait_until = None
        self.returning_home = True
        self.mission_status = "RETURNING_HOME"
        self.error_code = "NONE"
        self._reset_line_timers()
        plan = self.router.shortest_path(self.current_node, self.current_heading, self.router.home_node)
        if plan is None or len(plan.nodes) <= 1:
            self.returning_home = False
            self.active_goal_node = None
            self.active_route = None
            self.mission_status = "COMPLETED"
            self._set_state("IDLE")
            return
        self.active_goal_node = self.router.home_node
        self.active_route = plan
        if self.current_node in plan.turn_actions and plan.turn_actions[self.current_node] != TurnAction.STRAIGHT:
            self._execute_turn_or_reverse(
                plan.turn_actions[self.current_node],
                plan.exit_headings[self.current_node],
                now_sec,
                skip_offset=True,
            )
        else:
            self._set_state("LANE_FOLLOWING")

    def _finish_current_inspection(self, now_sec: float) -> None:
        if self.target_plots and self.target_plots[0] == self.current_plot:
            self.target_plots.pop(0)
        aruco_id = self.router.plot_node_id(self.current_plot) if self.current_plot in self.router.plot_to_aruco else self.current_node
        self._id_cooldown_until[aruco_id] = now_sec + self.cfg.aruco_id_cooldown_sec
        self.current_plot = 0
        self.error_code = "NONE"
        self._reset_line_timers()

        if self.target_plots and self._plan_to_next_target():
            # Lanjut ke target tray berikutnya
            if self.active_route and self.current_node in self.active_route.turn_actions:
                act = self.active_route.turn_actions[self.current_node]
                if act != TurnAction.STRAIGHT:
                    self._execute_turn_or_reverse(
                        act, self.active_route.exit_headings[self.current_node], now_sec, skip_offset=True
                    )
                    return
            self._set_state("LANE_FOLLOWING")
            return

        # Tidak ada tray tersisa: cek auto return-to-home dengan jeda singkat (Point #2)
        if (
            self.cfg.return_home_after_mission
            and self.router.home_configured
            and self.current_node != self.router.home_node
        ):
            if self.cfg.return_home_delay_sec > 0.0:
                self.active_goal_node = self.router.home_node
                self.active_route = self.router.shortest_path(
                    self.current_node, self.current_heading, self.router.home_node
                )
                self._return_home_wait_until = now_sec + self.cfg.return_home_delay_sec
                self.mission_status = "WAITING_RETURN_HOME"
                self._set_state("IDLE")
            else:
                self._start_return_home_now(now_sec)
        else:
            self.active_goal_node = None
            self.active_route = None
            self.returning_home = False
            self._return_home_wait_until = None
            self.mission_status = "COMPLETED"
            self._set_state("IDLE")

    def _enter_intersection_turn(
        self,
        action: TurnAction,
        target_heading: Heading,
        now_sec: float,
        skip_offset: bool = False,
    ) -> None:
        self._turn_action = action
        self._turn_target_heading = target_heading
        self._turn_start_time = now_sec
        self._turn_saw_line_lost = False
        self._turn_lock_streak = 0
        self._settle_streak = 0
        if self.cfg.turn_completion_mode == "TIMED_BENCH_TEST":
            self._turn_phase = "SPIN"
        elif skip_offset:
            # Fase 1 aman: tengahkan & luruskan dulu di atas bata (vx=0) sebelum putar 180/90 deg!
            self._turn_phase = "PRE_CENTER"
        else:
            self._turn_phase = "OFFSET"
        self._set_state("INTERSECTION_TURN")
        self._reset_line_timers()

    def _trigger_fault_estop(self, error_code: str) -> None:
        self.error_code = error_code
        self.mission_status = "FAULT"
        self._set_state("EMERGENCY_STOP")
        self._reset_line_timers()

    def _status_signature(self) -> tuple:
        route_nodes = tuple(self.active_route.nodes) if self.active_route else ()
        return (
            self.state,
            self.mission_status,
            self.current_node,
            self.current_heading.value,
            self.current_plot,
            self.active_goal_node,
            self.returning_home,
            self.error_code,
            route_nodes,
        )

    # ------------------------------------------------------------------
    # Main Control Tick (20 Hz)
    # ------------------------------------------------------------------
    def step(self, vision: VisionInput, now_sec: float) -> StepOutput:
        prev_sig = self._status_signature()
        self.last_vision = vision
        arrived_evt: Optional[ArrivedNotification] = None

        dt = 0.05 if self._prev_step_time is None else max(0.005, min(0.25, now_sec - self._prev_step_time))
        self._prev_step_time = now_sec

        # Selalu tangkap marker HARD_STOP (ID 49) saat sedang bergerak
        if (
            self.state in ("LANE_FOLLOWING", "INTERSECTION_TURN")
            and vision.aruco_id >= 0
            and vision.marker_type == "HARD_STOP"
        ):
            self.last_aruco_id = vision.aruco_id
            self.last_marker_type = vision.marker_type
            self._trigger_fault_estop("HARD_STOP_MARKER")
            self.last_cmd = (0.0, 0.0, 0.0)
            return StepOutput(0.0, 0.0, 0.0, self.state, self._status_signature() != prev_sig, None)

        if self.state in ("IDLE", "PAUSED", "EMERGENCY_STOP"):
            # Cek jeda tunggu 3 detik sebelum otomatis pulang ke Home (Point #2)
            if self.state == "IDLE" and self._return_home_wait_until is not None:
                if now_sec >= self._return_home_wait_until:
                    self._start_return_home_now(now_sec)
                    self.last_cmd = (0.0, 0.0, 0.0)
                    return StepOutput(0.0, 0.0, 0.0, self.state, self._status_signature() != prev_sig, None)
            # Izinkan update posisi awal dari ArUco ketika IDLE normal (bukan sedang menunggu return home)
            if (
                self.state == "IDLE"
                and self._return_home_wait_until is None
                and vision.aruco_id >= 0
                and self.router.has_node(vision.aruco_id)
            ):
                self.current_node = vision.aruco_id
                self.last_aruco_id = vision.aruco_id
                self.last_marker_type = vision.marker_type
            self.last_cmd = (0.0, 0.0, 0.0)
            return StepOutput(0.0, 0.0, 0.0, self.state, self._status_signature() != prev_sig, None)

        if self.state == "STOP_AND_INSPECT":
            elapsed = now_sec - self._inspect_start_time
            if (
                self.cfg.control_mode == "STANDALONE"
                and self.cfg.standalone_inspect_wait_sec > 0.0
                and elapsed >= self.cfg.standalone_inspect_wait_sec
            ):
                self._finish_current_inspection(now_sec)
            elif elapsed >= self._inspect_timeout_sec and not self._inspect_timed_out:
                self._inspect_timed_out = True
                if self.cfg.auto_resume_on_timeout:
                    self._finish_current_inspection(now_sec)
                else:
                    # Default aman PRD Fase 2: tetap terkunci diam (0, 0, 0)!
                    self.error_code = "INSPECT_WAIT_TIMEOUT"
            self.last_cmd = (0.0, 0.0, 0.0)
            return StepOutput(0.0, 0.0, 0.0, self.state, self._status_signature() != prev_sig, None)

        if self.state == "INTERSECTION_TURN":
            vx, vy, wz = self._step_intersection_turn(vision, now_sec, dt)
            self.last_cmd = (vx, vy, wz)
            return StepOutput(vx, vy, wz, self.state, self._status_signature() != prev_sig, None)

        if self.state == "LANE_FOLLOWING":
            vx, vy, wz, arrived_evt = self._step_lane_following(vision, now_sec, dt)
            self.last_cmd = (vx, vy, wz)
            return StepOutput(vx, vy, wz, self.state, self._status_signature() != prev_sig, arrived_evt)

        self.last_cmd = (0.0, 0.0, 0.0)
        return StepOutput(0.0, 0.0, 0.0, self.state, self._status_signature() != prev_sig, None)

    def _step_lane_following(
        self, vision: VisionInput, now_sec: float, dt: float
    ) -> Tuple[float, float, float, Optional[ArrivedNotification]]:
        # 1. Cek ArUco Marker (dengan per-ID cooldown)
        if vision.aruco_id >= 0 and self.router.has_node(vision.aruco_id):
            aid = vision.aruco_id
            if now_sec >= self._id_cooldown_until.get(aid, 0.0):
                self.current_node = aid
                self.last_aruco_id = aid
                self.last_marker_type = vision.marker_type
                self._id_cooldown_until[aid] = now_sec + self.cfg.aruco_id_cooldown_sec

                # A) Apakah ini target petak inspeksi aktif? (Anti-salah hitung!)
                if self.target_plots:
                    expected_plot = self.target_plots[0]
                    if aid == self.router.plot_node_id(expected_plot):
                        evt = self._enter_stop_and_inspect(expected_plot, now_sec)
                        return (0.0, 0.0, 0.0, evt)

                # B) Apakah ini Home akhir setelah semua petak selesai?
                if not self.target_plots and aid == self.router.home_node:
                    self.active_goal_node = None
                    self.active_route = None
                    self.returning_home = False
                    self.travel_reverse = False
                    self._return_home_wait_until = None
                    self.mission_status = "COMPLETED"
                    self._set_state("IDLE")
                    return (0.0, 0.0, 0.0, None)

                # C) Cek aksi pada rute Dijkstra aktif — jika di luar rencana, AUTO RE-ROUTE!
                if self.active_goal_node is not None:
                    need_reroute = (
                        self.active_route is None
                        or aid not in self.active_route.nodes
                        or aid not in self.active_route.turn_actions
                    )
                    if need_reroute:
                        new_plan = self.router.shortest_path(aid, self._travel_heading(), self.active_goal_node)
                        if new_plan is not None:
                            self.active_route = new_plan
                            self.reroute_count += 1

                    if self.active_route and aid in self.active_route.turn_actions:
                        action = self.active_route.turn_actions[aid]
                        next_heading = self.active_route.exit_headings[aid]
                        if action != TurnAction.STRAIGHT:
                            self._execute_turn_or_reverse(action, next_heading, now_sec)
                            return (0.0, 0.0, 0.0, None)

        # 2. Proteksi simpangan kritis (anti jatuh ke petak sawah)
        if self.cfg.enable_critical_deviation_stop and vision.critical_deviation:
            self._trigger_fault_estop("LINE_DEVIATION_CRITICAL")
            return (0.0, 0.0, 0.0, None)

        # 3. Proteksi kehilangan garis > 1.0 detik
        if not vision.line_detected:
            if self._line_lost_since is None:
                self._line_lost_since = now_sec
            elif (now_sec - self._line_lost_since) >= self.cfg.line_lost_timeout_sec:
                self._trigger_fault_estop("LINE_LOST_TIMEOUT")
                return (0.0, 0.0, 0.0, None)
            # Selama < 1.0s, tahan pelan/diam sambil menunggu garis kembali
            return (0.0, 0.0, 0.0, None)

        self._line_lost_since = None

        # 4. Pelacak titik hijau (error_x) + bantuan pelurus miring aman + pelambatan maju halus
        # Tidak pernah berhenti total lalu memutar liar di tempat!
        hat_e, de_dt, hat_t, _ = self._update_ema(
            float(vision.error_x), float(vision.line_angle_error), dt
        )
        self._align_paused = False
        vy, wz = self._compute_green_dot_control(hat_e, de_dt, hat_t)
        vx_scale = max(0.45, 1.0 - 0.65 * min(1.0, abs(hat_e)))
        vx_mag = self.cfg.vx_cruise * vx_scale
        vx_eff = -vx_mag if self.travel_reverse else vx_mag
        return (vx_eff, vy, wz, None)

    def _step_intersection_turn(
        self, vision: VisionInput, now_sec: float, dt: float
    ) -> Tuple[float, float, float]:
        elapsed = now_sec - self._turn_start_time

        if elapsed >= self.cfg.turn_timeout_sec:
            self._trigger_fault_estop("TURN_TIMEOUT")
            return (0.0, 0.0, 0.0)

        # Tentukan arah putar (+wz = CCW/kiri, -wz = CW/kanan)
        spin_sign = -1.0 if self._turn_action == TurnAction.TURN_RIGHT_90 else 1.0

        if self.cfg.turn_completion_mode == "TIMED_BENCH_TEST":
            target_dur = (
                self.cfg.bench_uturn_180_sec
                if self._turn_action == TurnAction.UTURN_180
                else self.cfg.bench_turn_90_sec
            )
            if elapsed >= target_dur:
                self.current_heading = self._turn_target_heading
                self._plan_to_next_target()
                self._set_state("LANE_FOLLOWING")
                self._reset_line_timers()
                return (0.0, 0.0, 0.0)
            return (0.0, 0.0, spin_sign * abs(self.cfg.turn_wz_speed))

        # ------------------------------------------------------------------
        # Mode Lapangan Nyata (LINE_REACQUIRE): Bersih & Fokus Titik Hijau
        # ------------------------------------------------------------------

        # FASE 1A: PRE_CENTER (vx=0, wz=0 -> HANYA geser vy ke titik hijau, maks 0.8s!)
        if self._turn_phase == "PRE_CENTER":
            if elapsed >= self.cfg.pre_center_max_sec or not vision.line_detected:
                self._turn_phase = "SPIN"
                self._turn_start_time = now_sec
                self._turn_saw_line_lost = False
                self._turn_lock_streak = 0
                return (0.0, 0.0, 0.0)

            err = float(vision.error_x)
            if abs(err) <= self.cfg.settle_err_x:
                self._settle_streak += 1
                if self._settle_streak >= 2:
                    self._turn_phase = "SPIN"
                    self._turn_start_time = now_sec
                    self._turn_saw_line_lost = False
                    self._turn_lock_streak = 0
                    return (0.0, 0.0, 0.0)
            else:
                self._settle_streak = 0

            vy = _clamp(-(self.cfg.kp_vy * err), -self.cfg.vy_max, self.cfg.vy_max)
            return (0.0, vy, 0.0)

        # FASE 1B: OFFSET (maju pelan ke tengah persimpangan sebelum belok 90 deg)
        if self._turn_phase == "OFFSET":
            if elapsed < self.cfg.turn_offset_sec:
                return (self.cfg.vx_cruise, 0.0, 0.0)
            self._turn_phase = "SPIN"
            self._turn_start_time = now_sec
            self._turn_saw_line_lost = False
            self._turn_lock_streak = 0
            return (0.0, 0.0, 0.0)

        # FASE 2: SPIN (ramp 0.4s -> putar pelan 0.18 rad/s -> rem 50% -> kunci titik hijau 3 frame!)
        if self._turn_phase == "SPIN":
            ramp = min(1.0, elapsed / max(0.05, self.cfg.turn_ramp_sec))
            spin_wz = spin_sign * abs(self.cfg.turn_wz_speed) * ramp

            if not vision.line_detected or abs(vision.error_x) > 0.55:
                self._turn_saw_line_lost = True

            req_blind = (
                self.cfg.uturn_blind_sec
                if self._turn_action == TurnAction.UTURN_180
                else self.cfg.turn_blind_sec
            )
            if elapsed >= req_blind and self._turn_saw_line_lost and vision.line_detected:
                # Rem 50% saat garis balik mulai masuk ROI agar titik hijau berhenti pas di tengah
                if abs(vision.error_x) <= 0.45:
                    spin_wz *= 0.5

                # Kunci murni pada titik hijau (|error_x| <= 0.14 stabil >= 3 frame)
                if abs(vision.error_x) <= self.cfg.turn_lock_err_x:
                    self._turn_lock_streak += 1
                    if self._turn_lock_streak >= self.cfg.turn_lock_frames:
                        self._turn_phase = "POST_SETTLE"
                        self._turn_start_time = now_sec
                        self._settle_streak = 0
                        self._reset_line_timers()
                        return (0.0, 0.0, 0.0)
                else:
                    self._turn_lock_streak = 0

            return (0.0, 0.0, spin_wz)

        # FASE 3: POST_SETTLE (jeda singkat 0.5s, vx=0, wz=0, hanya rapikan vy ke titik hijau lalu jalan)
        if self._turn_phase == "POST_SETTLE":
            if elapsed >= self.cfg.post_settle_max_sec:
                self.current_heading = self._turn_target_heading
                self._plan_to_next_target()
                self._set_state("LANE_FOLLOWING")
                self._reset_line_timers()
                return (0.0, 0.0, 0.0)

            if not vision.line_detected:
                return (0.0, 0.0, 0.0)

            err = float(vision.error_x)
            if abs(err) <= self.cfg.settle_err_x:
                self._settle_streak += 1
                if self._settle_streak >= 2:
                    self.current_heading = self._turn_target_heading
                    self._plan_to_next_target()
                    self._set_state("LANE_FOLLOWING")
                    self._reset_line_timers()
                    return (0.0, 0.0, 0.0)
            else:
                self._settle_streak = 0

            vy = _clamp(-(self.cfg.kp_vy * err), -self.cfg.vy_max, self.cfg.vy_max)
            return (0.0, vy, 0.0)

        return (0.0, 0.0, 0.0)

    def get_dashboard_state(self) -> dict:
        return {
            "fsm_state": self.state,
            "mission_id": self.mission_id,
            "mission_status": self.mission_status,
            "error_code": self.error_code,
            "current_node": self.current_node,
            "current_heading": self.current_heading.value,
            "current_plot": self.current_plot,
            "remaining_plots": list(self.target_plots),
            "active_goal_node": self.active_goal_node,
            "planned_nodes": self.active_route.nodes if self.active_route else [],
            "planned_actions": {
                str(k): v.value for k, v in (self.active_route.turn_actions.items() if self.active_route else [])
            },
            "reroute_count": self.reroute_count,
            "returning_home": self.returning_home,
            "travel_reverse": self.travel_reverse,
            "waiting_return_home": self._return_home_wait_until is not None,
            "align_paused": self._align_paused,
            "turn_action": self._turn_action.value if self.state == "INTERSECTION_TURN" else "NONE",
            "turn_phase": self._turn_phase if self.state == "INTERSECTION_TURN" else "IDLE",
            "turn_mode": self.cfg.turn_completion_mode,
            "home_configured": self.router.home_configured,
            "available_plots": list(self.router.available_plots),
            "map_layout": self.router.to_ui_dict(),
            "cmd_vel": {
                "vx": round(self.last_cmd[0], 3),
                "vy": round(self.last_cmd[1], 3),
                "wz": round(self.last_cmd[2], 3),
            },
            "vision": {
                "line_detected": self.last_vision.line_detected,
                "error_x": round(self.last_vision.error_x, 3),
                "critical_deviation": self.last_vision.critical_deviation,
                "aruco_id": self.last_vision.aruco_id,
                "marker_type": self.last_vision.marker_type,
                "fps": round(self.last_vision.vision_fps, 1),
            },
        }
