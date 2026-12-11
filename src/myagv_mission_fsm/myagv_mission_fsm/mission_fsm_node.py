#!/usr/bin/env python3
"""
ROS 2 Node: mission_fsm_node (Python rclpy)
Menghubungkan /agv/line_vision -> Dijkstra + PID + FSM -> /cmd_vel, /agv/fsm_status, /agv/arrived_event.
"""

import json
import os
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from myagv_interfaces.msg import ArrivedEvent, EstopCmd, FsmStatus, InspectCmd, LineVision, MissionCmd
from myagv_mission_fsm.fsm_core import FsmConfig, MissionFsmCore, VisionInput
from myagv_mission_fsm.graph_router import GraphRouter
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


class MissionFsmNode(Node):
    def __init__(self):
        super().__init__("mission_fsm_node")

        default_map = os.path.join(
            get_package_share_directory("myagv_mission_fsm"),
            "config",
            "map_2x2.yaml",
        )
        default_custom_map = os.path.expanduser("~/myagv_v2_ws/config_runtime/custom_map_2x2.yaml")
        map_file = self.declare_parameter("map_file", default_map).get_parameter_value().string_value
        custom_map_file = self.declare_parameter("custom_map_file", default_custom_map).get_parameter_value().string_value
        active_map_file = custom_map_file if (custom_map_file and os.path.exists(custom_map_file)) else map_file
        self.router = GraphRouter.from_yaml_file(active_map_file)

        cfg = FsmConfig(
            control_mode=self.declare_parameter("control_mode", "STANDALONE").value,
            vx_cruise=float(self.declare_parameter("vx_cruise", 0.12).value),
            vy_max=float(self.declare_parameter("vy_max", 0.15).value),
            wz_max=float(self.declare_parameter("wz_max", 0.55).value),
            kp_vy=float(self.declare_parameter("kp_vy", 0.08).value),
            kd_vy=float(self.declare_parameter("kd_vy", 0.012).value),
            kp_wz=float(self.declare_parameter("kp_wz", 0.20).value),
            kd_wz=float(self.declare_parameter("kd_wz", 0.025).value),
            kp_tilt=float(self.declare_parameter("kp_tilt", 0.18).value),
            ema_alpha=float(self.declare_parameter("ema_alpha", 0.45).value),
            deadband_err_x=float(self.declare_parameter("deadband_err_x", 0.025).value),
            deadband_theta=float(self.declare_parameter("deadband_theta", 0.04).value),
            line_lost_timeout_sec=float(self.declare_parameter("line_lost_timeout_sec", 1.5).value),
            enable_critical_deviation_stop=bool(self.declare_parameter("enable_critical_deviation_stop", True).value),
            uturn_mode=str(self.declare_parameter("uturn_mode", "SPIN_180").value),
            turn_completion_mode=self.declare_parameter("turn_completion_mode", "TIMED_BENCH_TEST").value,
            turn_offset_sec=float(self.declare_parameter("turn_offset_sec", 0.90).value),
            turn_blind_sec=float(self.declare_parameter("turn_blind_sec", 1.00).value),
            uturn_blind_sec=float(self.declare_parameter("uturn_blind_sec", 2.20).value),
            turn_ramp_sec=float(self.declare_parameter("turn_ramp_sec", 0.40).value),
            turn_lock_err_x=float(self.declare_parameter("turn_lock_err_x", 0.14).value),
            turn_lock_frames=int(self.declare_parameter("turn_lock_frames", 3).value),
            pre_center_max_sec=float(self.declare_parameter("pre_center_max_sec", 0.80).value),
            post_settle_max_sec=float(self.declare_parameter("post_settle_max_sec", 0.50).value),
            settle_err_x=float(self.declare_parameter("settle_err_x", 0.10).value),
            bench_turn_90_sec=float(self.declare_parameter("bench_turn_90_sec", 1.50).value),
            bench_uturn_180_sec=float(self.declare_parameter("bench_uturn_180_sec", 2.80).value),
            turn_wz_speed=float(self.declare_parameter("turn_wz_speed", 0.18).value),
            turn_reacquire_error_thresh=float(self.declare_parameter("turn_reacquire_error_thresh", 0.25).value),
            turn_timeout_sec=float(self.declare_parameter("turn_timeout_sec", 22.0).value),
            aruco_id_cooldown_sec=float(self.declare_parameter("aruco_id_cooldown_sec", 3.0).value),
            standalone_inspect_wait_sec=float(self.declare_parameter("standalone_inspect_wait_sec", 0.0).value),
            default_inspect_timeout_sec=float(self.declare_parameter("default_inspect_timeout_sec", 60.0).value),
            auto_resume_on_timeout=bool(self.declare_parameter("auto_resume_on_timeout", False).value),
            return_home_after_mission=bool(self.declare_parameter("return_home_after_mission", True).value),
            return_home_delay_sec=float(self.declare_parameter("return_home_delay_sec", 3.0).value),
        )
        self.fsm = MissionFsmCore(self.router, cfg)
        self.latest_vision = VisionInput()
        self._last_vision_rx_mono: float = 0.0
        self._vision_stale_hold_logged: bool = False

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status_pub = self.create_publisher(FsmStatus, "/agv/fsm_status", 10)
        self.arrived_pub = self.create_publisher(ArrivedEvent, "/agv/arrived_event", 10)
        self.debug_pub = self.create_publisher(String, "/agv/fsm_debug_json", 10)

        # Subscribers
        self.create_subscription(LineVision, "/agv/line_vision", self._on_vision, qos_profile_sensor_data)
        self.create_subscription(MissionCmd, "/agv/mission_cmd", self._on_mission_cmd, 10)
        self.create_subscription(InspectCmd, "/agv/inspect_cmd", self._on_inspect_cmd, 10)
        self.create_subscription(EstopCmd, "/agv/estop_cmd", self._on_estop_cmd, 10)
        self.create_subscription(String, "/agv/map_reload_json", self._on_map_reload, 10)

        rate_hz = max(5.0, float(self.declare_parameter("loop_rate_hz", 20.0).value))
        self._tick_count = 0
        self.create_timer(1.0 / rate_hz, self._on_control_tick)

        self._publish_status()
        self._publish_debug_now()
        self.get_logger().info(
            f"mission_fsm_node started | mode={cfg.control_mode} | turn_mode={cfg.turn_completion_mode} | "
            f"map={active_map_file} | home_configured={self.router.home_configured} | "
            f"start_node={self.fsm.current_node} ({self.fsm.current_heading.value})"
        )

    def _on_vision(self, msg: LineVision) -> None:
        self._last_vision_rx_mono = time.monotonic()
        self._vision_stale_hold_logged = False
        self.latest_vision = VisionInput(
            error_x=float(msg.error_x),
            line_angle_error=float(msg.line_angle_error),
            line_detected=bool(msg.line_detected),
            critical_deviation=bool(msg.critical_deviation),
            aruco_id=int(msg.aruco_id),
            marker_type=str(msg.marker_type),
            aruco_center_y=float(msg.aruco_center_y),
            vision_fps=float(msg.vision_fps),
        )

    def _publish_debug_now(self) -> None:
        dbg = String()
        dbg.data = json.dumps(self.fsm.get_dashboard_state())
        self.debug_pub.publish(dbg)

    def _on_map_reload(self, msg: String) -> None:
        try:
            map_data = json.loads(msg.data)
            new_router = GraphRouter(map_data)
            ok, reason = self.fsm.reload_router(new_router)
            if ok:
                self.router = new_router
                self.get_logger().info(
                    f"Map hot-reloaded! home_configured={new_router.home_configured} | "
                    f"plots={new_router.available_plots} | start_node={self.fsm.current_node} ({self.fsm.current_heading.value})"
                )
            else:
                self.get_logger().warn(f"Map reload ditolak: {reason}")
        except Exception as exc:
            self.get_logger().error(f"Gagal hot-reload peta custom: {exc}")
        self._publish_status()
        self._publish_debug_now()

    def _on_mission_cmd(self, msg: MissionCmd) -> None:
        status, reason = self.fsm.handle_mission_cmd(
            action=msg.action,
            plots=list(msg.plots),
            mission_id=msg.mission_id,
            inspect_timeout_sec=int(msg.inspect_timeout_sec),
            now_sec=time.monotonic(),
        )
        self.get_logger().info(f"MissionCmd action={msg.action} plots={list(msg.plots)} -> {status} ({reason})")
        self._publish_status(ref_msg_id=msg.msg_id, ack_status=status, ack_reason=reason)
        self._publish_debug_now()

    def _on_inspect_cmd(self, msg: InspectCmd) -> None:
        status, reason = self.fsm.handle_inspect_cmd(
            action=msg.action,
            plot_id=int(msg.plot_id),
            mission_id=msg.mission_id,
            extend_sec=int(msg.extend_sec),
            now_sec=time.monotonic(),
        )
        self.get_logger().info(f"InspectCmd action={msg.action} plot={msg.plot_id} -> {status} ({reason})")
        self._publish_status(ref_msg_id=msg.msg_id, ack_status=status, ack_reason=reason)
        self._publish_debug_now()

    def _on_estop_cmd(self, msg: EstopCmd) -> None:
        status, reason = self.fsm.handle_estop_cmd(action=msg.action, reason=msg.reason)
        self.get_logger().warn(f"EstopCmd action={msg.action} reason={msg.reason} -> {status} ({reason})")
        if msg.action == "STOP":
            self.cmd_vel_pub.publish(Twist())
        self._publish_status(ref_msg_id=msg.msg_id, ack_status=status, ack_reason=reason)
        self._publish_debug_now()

    def _publish_status(self, ref_msg_id: str = "", ack_status: str = "", ack_reason: str = "") -> None:
        msg = FsmStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.fsm_state = self.fsm.state
        msg.mission_id = self.fsm.mission_id
        msg.mission_status = self.fsm.mission_status
        msg.current_plot = int(self.fsm.current_plot)
        msg.target_plot = int(self.fsm.target_plots[0]) if self.fsm.target_plots else 0
        msg.remaining_plots = [int(p) for p in self.fsm.target_plots]
        msg.current_node = int(self.fsm.current_node)
        msg.current_heading = str(self.fsm.current_heading.value)
        msg.planned_route = [int(n) for n in self.fsm.active_route.nodes] if self.fsm.active_route else []
        msg.returning_home = bool(self.fsm.returning_home)
        msg.last_aruco_id = int(self.fsm.last_aruco_id)
        msg.last_marker_type = str(self.fsm.last_marker_type)
        msg.error_code = str(self.fsm.error_code)
        msg.ref_msg_id = ref_msg_id
        msg.ack_status = ack_status
        msg.ack_reason = ack_reason
        self.status_pub.publish(msg)

    def _on_control_tick(self) -> None:
        now_mono = time.monotonic()
        # Fail-safe kamera USB freeze/putus (errno=19 / select() timeout):
        # JANGAN biarkan robot berputar atau melaju buta tanpa frame kamera baru!
        if self.fsm.state in ("LANE_FOLLOWING", "INTERSECTION_TURN"):
            vision_age = now_mono - self._last_vision_rx_mono if self._last_vision_rx_mono > 0.0 else 999.0
            if vision_age > 3.0:
                self.fsm._trigger_fault_estop("CAMERA_STREAM_TIMEOUT")
                self.cmd_vel_pub.publish(Twist())
                self.get_logger().error(
                    f"Kamera USB tidak mengirim frame > 3.0s ({vision_age:.1f}s) -> EMERGENCY_STOP (CAMERA_STREAM_TIMEOUT)"
                )
                self._publish_status()
                self._publish_debug_now()
                return
            hold_thresh = 0.5 if self.fsm.state == "INTERSECTION_TURN" else 0.8
            if vision_age > hold_thresh:
                self.cmd_vel_pub.publish(Twist())
                if not self._vision_stale_hold_logged:
                    self._vision_stale_hold_logged = True
                    self.get_logger().warn(
                        f"Kamera USB freeze ({vision_age:.1f}s) -> tahan motor (0,0,0) menunggu frame baru..."
                    )
                return

        out = self.fsm.step(self.latest_vision, now_mono)

        twist = Twist()
        twist.linear.x = float(out.vx)
        twist.linear.y = float(out.vy)
        twist.angular.z = float(out.wz)
        self.cmd_vel_pub.publish(twist)

        if out.arrived_event is not None:
            evt = ArrivedEvent()
            evt.header.stamp = self.get_clock().now().to_msg()
            evt.mission_id = out.arrived_event.mission_id
            evt.plot_id = int(out.arrived_event.plot_id)
            evt.aruco_id = int(out.arrived_event.aruco_id)
            evt.fsm_state = "STOP_AND_INSPECT"
            evt.ready_for_inspection = True
            self.arrived_pub.publish(evt)
            self.get_logger().info(
                f"ARRIVED_AT_PLOT: plot_id={evt.plot_id}, aruco_id={evt.aruco_id}, mission={evt.mission_id}"
            )

        if out.state_changed:
            self.get_logger().info(
                f"FSM -> {self.fsm.state} | node={self.fsm.current_node} ({self.fsm.current_heading.value}) | "
                f"err={self.fsm.error_code}"
            )
            self._publish_status()
            self._publish_debug_now()

        # Publish lightweight dashboard JSON at ~5 Hz
        self._tick_count += 1
        if self._tick_count % 4 == 0:
            self._publish_debug_now()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionFsmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_vel_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
