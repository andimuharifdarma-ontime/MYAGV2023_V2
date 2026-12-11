#!/usr/bin/env python3
"""
ROS 2 Node: mqtt_bridge_node (Python rclpy + paho-mqtt) — Fase 2
Menghubungkan broker MQTT (Jetson Nano eth0 atau Mosquitto BibitLive) dengan
mission_fsm_node melalui topik ROS internal (/agv/*), dengan:
  - LWT ONLINE/OFFLINE (retained)
  - Validasi kontrak JSON ketat, penolakan retained cmd/*, dan LRU dedup 100 msg_id
  - Jalur prioritas rendah-latensi untuk cmd/estop (< 100 ms)
  - Fail-safe putus koneksi MQTT (SAFE_STOP / FINISH_TO_NEXT_STOP)
  - Heartbeat 2.0 detik super ringan (< 5% CPU Pi 4, tanpa psutil)
"""

from collections import OrderedDict
import json
import os
import threading
import time
from typing import Dict, Optional, Tuple

from geometry_msgs.msg import Twist
from myagv_interfaces.msg import ArrivedEvent, EstopCmd, FsmStatus, InspectCmd, LineVision, MissionCmd
from myagv_mqtt_bridge.protocol_validator import (
    MsgIdDedupCache,
    build_ack_payload,
    build_arrived_payload,
    build_heartbeat_payload,
    build_online_payload,
    build_state_payload,
    now_epoch_ms,
    validate_cmd_estop,
    validate_cmd_inspect,
    validate_cmd_mission,
)
import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class LinuxSystemTelemetry:
    """Pembaca CPU% & suhu Pi 4 ultra-ringan via /proc/stat dan /sys/class/thermal (tanpa psutil)."""

    def __init__(self) -> None:
        self._prev_total: Optional[int] = None
        self._prev_idle: Optional[int] = None

    def read_cpu_percent(self) -> float:
        try:
            with open("/proc/stat", "r", encoding="utf-8") as f:
                first_line = f.readline().strip()
            parts = first_line.split()
            if len(parts) < 5 or parts[0] != "cpu":
                return 0.0
            vals = [int(v) for v in parts[1:]]
            idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
            total = sum(vals)
            if self._prev_total is None or self._prev_idle is None:
                self._prev_total = total
                self._prev_idle = idle
                return 0.0
            d_total = total - self._prev_total
            d_idle = idle - self._prev_idle
            self._prev_total = total
            self._prev_idle = idle
            if d_total <= 0:
                return 0.0
            return max(0.0, min(100.0, 100.0 * (d_total - d_idle) / d_total))
        except OSError:
            return 0.0

    @staticmethod
    def read_cpu_temp_c() -> float:
        try:
            with open("/sys/class/thermal/thermal_zone0/temp", "r", encoding="utf-8") as f:
                milli_c = int(f.read().strip())
            return milli_c / 1000.0
        except (OSError, ValueError):
            return 0.0


class MqttBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("mqtt_bridge_node")

        # Parameter koneksi & protokol (seluruhnya dapat dikonfigurasi via YAML / launch arg)
        self.broker_host = str(self.declare_parameter("broker_host", "192.168.50.1").value)
        self.broker_port = int(self.declare_parameter("broker_port", 1883).value)
        self.client_id = str(self.declare_parameter("client_id", "myagv_01_bridge").value)
        self.robot_id = str(self.declare_parameter("robot_id", "myagv_01").value)
        self.screenhouse_id = int(self.declare_parameter("screenhouse_id", 1).value)
        self.topic_prefix = str(
            self.declare_parameter("topic_prefix", "screenhouse/agv/myagv_01").value
        ).rstrip("/")
        self.username = str(self.declare_parameter("username", "").value)
        self.password = str(self.declare_parameter("password", "").value)
        self.use_tls = bool(self.declare_parameter("use_tls", False).value)
        self.keepalive_sec = int(self.declare_parameter("keepalive_sec", 10).value)
        self.heartbeat_interval_sec = max(
            0.5, float(self.declare_parameter("heartbeat_interval_sec", 2.0).value)
        )
        self.reconnect_min_sec = max(1, int(self.declare_parameter("reconnect_min_sec", 1).value))
        self.reconnect_max_sec = max(
            self.reconnect_min_sec, int(self.declare_parameter("reconnect_max_sec", 15).value)
        )
        self.disconnect_timeout_sec = max(
            1.0, float(self.declare_parameter("disconnect_timeout_sec", 5.0).value)
        )
        self.disconnect_policy = str(
            self.declare_parameter("disconnect_policy", "SAFE_STOP").value
        ).upper()
        dedup_size = int(self.declare_parameter("dedup_cache_size", 100).value)

        # Pemetaan topik MQTT lengkap
        self.topic_cmd_mission = f"{self.topic_prefix}/cmd/mission"
        self.topic_cmd_inspect = f"{self.topic_prefix}/cmd/inspect"
        self.topic_cmd_estop = f"{self.topic_prefix}/cmd/estop"
        self.topic_status_online = f"{self.topic_prefix}/status/online"
        self.topic_status_state = f"{self.topic_prefix}/status/state"
        self.topic_event_arrived = f"{self.topic_prefix}/event/arrived"
        self.topic_status_ack = f"{self.topic_prefix}/status/ack"
        self.topic_status_heartbeat = f"{self.topic_prefix}/status/heartbeat"

        # State internal thread-safe
        self._lock = threading.Lock()
        self._start_mono = time.monotonic()
        self._dedup_cache = MsgIdDedupCache(max_size=dedup_size)
        self._pending_ack_topics: "OrderedDict[str, str]" = OrderedDict()
        self._arrived_seq = 0
        self._connected = False
        self._ever_connected = False
        self._disconnected_since: Optional[float] = None
        self._disconnect_failsafe_triggered = False

        # Snapshot status ROS terakhir
        self._latest_state_payload: Optional[Dict] = None
        self._latest_fsm_state: str = "IDLE"
        self._latest_current_node: int = 0
        self._latest_current_heading: str = "N"
        self._latest_aruco_id: int = -1
        self._latest_vision_fps: float = 0.0
        self._latest_line_detected: bool = False
        self._latest_line_error_x: float = 0.0

        self._telemetry = LinuxSystemTelemetry()

        # ROS 2 Publishers (ke mission_fsm_node & emergency zero-twist langsung ke motor)
        self.mission_cmd_pub = self.create_publisher(MissionCmd, "/agv/mission_cmd", 10)
        self.inspect_cmd_pub = self.create_publisher(InspectCmd, "/agv/inspect_cmd", 10)
        self.estop_cmd_pub = self.create_publisher(EstopCmd, "/agv/estop_cmd", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # ROS 2 Subscribers (dari mission_fsm_node & line_vision_node)
        self.create_subscription(FsmStatus, "/agv/fsm_status", self._on_fsm_status, 10)
        self.create_subscription(ArrivedEvent, "/agv/arrived_event", self._on_arrived_event, 10)
        self.create_subscription(
            LineVision, "/agv/line_vision", self._on_line_vision, qos_profile_sensor_data
        )

        # Inisialisasi client paho-mqtt (kompatibel v1.x Ubuntu 22.04 apt & v2.x pip)
        self._client = self._create_mqtt_client()
        self._configure_mqtt_client()

        # Timer heartbeat (default 2.0s) & watchdog fail-safe putus koneksi (2 Hz)
        self.create_timer(self.heartbeat_interval_sec, self._on_heartbeat_timer)
        self.create_timer(0.5, self._on_disconnect_watchdog_timer)

        self.get_logger().info(
            f"mqtt_bridge_node started | broker={self.broker_host}:{self.broker_port} | "
            f"prefix={self.topic_prefix} | sh={self.screenhouse_id} | policy={self.disconnect_policy}"
        )

    # ------------------------------------------------------------------
    # MQTT Client Setup (Kompatibel paho-mqtt 1.x & 2.x)
    # ------------------------------------------------------------------

    def _create_mqtt_client(self) -> mqtt.Client:
        if hasattr(mqtt, "CallbackAPIVersion"):
            return mqtt.Client(
                callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
                client_id=self.client_id,
                clean_session=True,
            )
        return mqtt.Client(client_id=self.client_id, clean_session=True)

    def _configure_mqtt_client(self) -> None:
        if self.username:
            self._client.username_pw_set(self.username, self.password)
        if self.use_tls:
            self._client.tls_set()

        # LWT wajib dipasang sebelum connect (QoS 1, retained)
        lwt_payload = json.dumps(
            build_online_payload(
                self.robot_id,
                self.screenhouse_id,
                online=False,
                reason="lwt_unexpected_disconnect",
            )
        )
        self._client.will_set(self.topic_status_online, payload=lwt_payload, qos=1, retain=True)

        self._client.reconnect_delay_set(
            min_delay=self.reconnect_min_sec, max_delay=self.reconnect_max_sec
        )
        self._client.on_connect = self._on_mqtt_connect
        self._client.on_disconnect = self._on_mqtt_disconnect
        self._client.on_message = self._on_mqtt_message

        # Non-blocking async connect + background network thread
        self._client.connect_async(self.broker_host, self.broker_port, keepalive=self.keepalive_sec)
        self._client.loop_start()

    @staticmethod
    def _extract_rc_int(rc_obj) -> int:
        if rc_obj is None:
            return 0
        if isinstance(rc_obj, int):
            return rc_obj
        if hasattr(rc_obj, "value"):
            try:
                return int(rc_obj.value)
            except (TypeError, ValueError):
                pass
        return 0 if str(rc_obj).lower() in ("success", "normal disconnection", "0") else 1

    def _publish_json(self, topic: str, payload: Dict, qos: int = 1, retain: bool = False) -> None:
        try:
            self._client.publish(topic, payload=json.dumps(payload), qos=qos, retain=retain)
        except Exception as exc:
            self.get_logger().warn(f"MQTT publish failed ({topic}): {exc}")

    def _on_mqtt_connect(self, client, userdata, flags, reason_code, properties=None) -> None:
        rc = self._extract_rc_int(reason_code)
        if rc != 0:
            self.get_logger().warn(f"MQTT connect rejected (rc={reason_code})")
            return

        with self._lock:
            self._connected = True
            self._ever_connected = True
            self._disconnected_since = None
            self._disconnect_failsafe_triggered = False
            latest_state = dict(self._latest_state_payload) if self._latest_state_payload else None

        # Subscribe seluruh topik perintah QoS 1
        client.subscribe(
            [
                (self.topic_cmd_mission, 1),
                (self.topic_cmd_inspect, 1),
                (self.topic_cmd_estop, 1),
            ]
        )

        # Publikasikan status ONLINE (retained) + snapshot state terakhir
        online_payload = build_online_payload(self.robot_id, self.screenhouse_id, online=True)
        self._publish_json(self.topic_status_online, online_payload, qos=1, retain=True)
        if latest_state is not None:
            latest_state["timestamp"] = now_epoch_ms()
            latest_state["online"] = True
            self._publish_json(self.topic_status_state, latest_state, qos=1, retain=True)

        self.get_logger().info(
            f"MQTT connected -> subscribed to {self.topic_prefix}/cmd/{{mission,inspect,estop}}"
        )

    def _on_mqtt_disconnect(self, client, userdata, *args) -> None:
        # paho v1: (rc,); paho v2: (disconnect_flags, reason_code, properties)
        rc_raw = args[1] if len(args) >= 2 else (args[0] if args else 0)
        with self._lock:
            was_connected = self._connected
            self._connected = False
            if self._disconnected_since is None:
                self._disconnected_since = time.monotonic()
        if was_connected:
            self.get_logger().warn(f"MQTT disconnected (reason={rc_raw}); waiting auto-reconnect...")

    # ------------------------------------------------------------------
    # Inbound MQTT Commands -> ROS 2 Internal Topics
    # ------------------------------------------------------------------

    def _remember_ack_topic(self, msg_id: str, topic_suffix: str) -> None:
        if not msg_id:
            return
        with self._lock:
            self._pending_ack_topics[msg_id] = topic_suffix
            while len(self._pending_ack_topics) > 200:
                self._pending_ack_topics.popitem(last=False)

    def _pop_ack_topic(self, msg_id: str) -> str:
        with self._lock:
            return self._pending_ack_topics.pop(msg_id, "cmd/mission")

    def _publish_ack_now(self, ref_msg_id: str, topic_suffix: str, status: str, reason: str) -> None:
        with self._lock:
            fsm_state = self._latest_fsm_state
        ack = build_ack_payload(
            self.robot_id,
            self.screenhouse_id,
            ref_msg_id=ref_msg_id,
            topic_suffix=topic_suffix,
            status=status,
            reason=reason,
            fsm_state=fsm_state,
        )
        self._publish_json(self.topic_status_ack, ack, qos=1, retain=False)

    def _on_mqtt_message(self, client, userdata, msg) -> None:
        topic = msg.topic
        retained = bool(getattr(msg, "retain", False))
        payload = msg.payload

        if topic == self.topic_cmd_estop:
            with self._lock:
                res = validate_cmd_estop(payload, retained=retained, dedup_cache=self._dedup_cache)
            if not res.ok:
                self.get_logger().warn(
                    f"cmd/estop rejected ({res.ack_status}: {res.reason}, msg_id={res.msg_id})"
                )
                self._publish_ack_now(res.msg_id, "cmd/estop", res.ack_status, res.reason)
                return

            # Jalur prioritas tinggi < 100 ms: langsung hentikan roda sebelum menunggu tick FSM!
            if res.data["action"] == "STOP":
                self.cmd_vel_pub.publish(Twist())

            self._remember_ack_topic(res.msg_id, "cmd/estop")
            ros_msg = EstopCmd()
            ros_msg.header.stamp = self.get_clock().now().to_msg()
            ros_msg.msg_id = res.data["msg_id"]
            ros_msg.action = res.data["action"]
            ros_msg.reason = res.data["reason"]
            self.estop_cmd_pub.publish(ros_msg)
            return

        if topic == self.topic_cmd_mission:
            with self._lock:
                res = validate_cmd_mission(payload, retained=retained, dedup_cache=self._dedup_cache)
            if not res.ok:
                self.get_logger().warn(
                    f"cmd/mission rejected ({res.ack_status}: {res.reason}, msg_id={res.msg_id})"
                )
                self._publish_ack_now(res.msg_id, "cmd/mission", res.ack_status, res.reason)
                return

            self._remember_ack_topic(res.msg_id, "cmd/mission")
            ros_msg = MissionCmd()
            ros_msg.header.stamp = self.get_clock().now().to_msg()
            ros_msg.msg_id = res.data["msg_id"]
            ros_msg.mission_id = res.data["mission_id"]
            ros_msg.action = res.data["action"]
            ros_msg.plots = [int(p) for p in res.data["plots"]]
            ros_msg.inspect_timeout_sec = int(res.data["inspect_timeout_sec"])
            self.mission_cmd_pub.publish(ros_msg)
            return

        if topic == self.topic_cmd_inspect:
            with self._lock:
                res = validate_cmd_inspect(payload, retained=retained, dedup_cache=self._dedup_cache)
            if not res.ok:
                self.get_logger().warn(
                    f"cmd/inspect rejected ({res.ack_status}: {res.reason}, msg_id={res.msg_id})"
                )
                self._publish_ack_now(res.msg_id, "cmd/inspect", res.ack_status, res.reason)
                return

            self._remember_ack_topic(res.msg_id, "cmd/inspect")
            ros_msg = InspectCmd()
            ros_msg.header.stamp = self.get_clock().now().to_msg()
            ros_msg.msg_id = res.data["msg_id"]
            ros_msg.mission_id = res.data["mission_id"]
            ros_msg.plot_id = int(res.data["plot_id"])
            ros_msg.action = res.data["action"]
            ros_msg.extend_sec = int(res.data["extend_sec"])
            self.inspect_cmd_pub.publish(ros_msg)

    # ------------------------------------------------------------------
    # ROS 2 Callbacks -> Outbound MQTT Status / Arrived / ACK / Heartbeat
    # ------------------------------------------------------------------

    def _on_fsm_status(self, msg: FsmStatus) -> None:
        state_payload = build_state_payload(
            self.robot_id,
            self.screenhouse_id,
            fsm_state=msg.fsm_state,
            mission_id=msg.mission_id,
            mission_status=msg.mission_status,
            current_plot=msg.current_plot,
            target_plot=msg.target_plot,
            remaining_plots=list(msg.remaining_plots),
            current_node=msg.current_node,
            current_heading=msg.current_heading,
            planned_route=list(msg.planned_route),
            returning_home=msg.returning_home,
            last_aruco_id=msg.last_aruco_id,
            last_marker_type=msg.last_marker_type,
            error_code=msg.error_code,
            online=True,
        )

        with self._lock:
            self._latest_state_payload = state_payload
            self._latest_fsm_state = msg.fsm_state
            self._latest_current_node = int(msg.current_node)
            self._latest_current_heading = str(msg.current_heading) or "N"
            self._latest_aruco_id = int(msg.last_aruco_id)
            connected = self._connected

        if connected:
            self._publish_json(self.topic_status_state, state_payload, qos=1, retain=True)
            if msg.ref_msg_id and msg.ack_status:
                topic_suffix = self._pop_ack_topic(msg.ref_msg_id)
                ack = build_ack_payload(
                    self.robot_id,
                    self.screenhouse_id,
                    ref_msg_id=msg.ref_msg_id,
                    topic_suffix=topic_suffix,
                    status=msg.ack_status,
                    reason=msg.ack_reason,
                    fsm_state=msg.fsm_state,
                )
                self._publish_json(self.topic_status_ack, ack, qos=1, retain=False)

    def _on_arrived_event(self, msg: ArrivedEvent) -> None:
        with self._lock:
            self._arrived_seq += 1
            seq = self._arrived_seq
            connected = self._connected

        if not connected:
            return

        payload = build_arrived_payload(
            self.robot_id,
            self.screenhouse_id,
            msg_id=f"{self.robot_id}-{now_epoch_ms()}-{seq:04d}",
            mission_id=msg.mission_id,
            plot_id=msg.plot_id,
            aruco_id=msg.aruco_id,
            fsm_state=msg.fsm_state,
            ready_for_inspection=msg.ready_for_inspection,
        )
        self._publish_json(self.topic_event_arrived, payload, qos=1, retain=False)

    def _on_line_vision(self, msg: LineVision) -> None:
        with self._lock:
            self._latest_vision_fps = float(msg.vision_fps)
            self._latest_line_detected = bool(msg.line_detected)
            self._latest_line_error_x = float(msg.error_x)
            if msg.aruco_id >= 0:
                self._latest_aruco_id = int(msg.aruco_id)

    def _on_heartbeat_timer(self) -> None:
        with self._lock:
            if not self._connected:
                return
            fsm_state = self._latest_fsm_state
            vision_fps = self._latest_vision_fps
            line_detected = self._latest_line_detected
            line_error_x = self._latest_line_error_x
            last_aruco_id = self._latest_aruco_id
            current_node = self._latest_current_node
            current_heading = self._latest_current_heading

        hb = build_heartbeat_payload(
            self.robot_id,
            self.screenhouse_id,
            uptime_sec=int(time.monotonic() - self._start_mono),
            fsm_state=fsm_state,
            cpu_percent=self._telemetry.read_cpu_percent(),
            cpu_temp_c=self._telemetry.read_cpu_temp_c(),
            vision_fps=vision_fps,
            line_detected=line_detected,
            line_error_x=line_error_x,
            last_aruco_id=last_aruco_id,
            current_node=current_node,
            current_heading=current_heading,
        )
        self._publish_json(self.topic_status_heartbeat, hb, qos=0, retain=False)

    def _on_disconnect_watchdog_timer(self) -> None:
        """Fail-safe PRD Fase 2 Section 7.1: jika MQTT terputus > disconnect_timeout_sec saat bergerak."""
        now = time.monotonic()
        trigger_safe_stop = False
        trigger_finish_note = False

        with self._lock:
            if self._connected or not self._ever_connected or self._disconnected_since is None:
                return
            elapsed = now - self._disconnected_since
            if elapsed < self.disconnect_timeout_sec or self._disconnect_failsafe_triggered:
                return
            if self._latest_fsm_state not in ("LANE_FOLLOWING", "INTERSECTION_TURN"):
                return
            self._disconnect_failsafe_triggered = True
            if self.disconnect_policy == "SAFE_STOP":
                trigger_safe_stop = True
            else:
                trigger_finish_note = True

        if trigger_safe_stop:
            self.get_logger().error(
                f"MQTT disconnect > {self.disconnect_timeout_sec:.1f}s while moving! "
                f"Triggering SAFE_STOP (MQTT_DISCONNECTED_STOP)."
            )
            self.cmd_vel_pub.publish(Twist())
            estop = EstopCmd()
            estop.header.stamp = self.get_clock().now().to_msg()
            estop.msg_id = f"failsafe-{now_epoch_ms()}"
            estop.action = "STOP"
            estop.reason = "MQTT_DISCONNECTED_STOP"
            self.estop_cmd_pub.publish(estop)
        elif trigger_finish_note:
            self.get_logger().warn(
                f"MQTT disconnect > {self.disconnect_timeout_sec:.1f}s (policy=FINISH_TO_NEXT_STOP); "
                f"robot will hold at next plot stop."
            )

    def shutdown(self) -> None:
        try:
            with self._lock:
                connected = self._connected
            if connected:
                offline = build_online_payload(
                    self.robot_id,
                    self.screenhouse_id,
                    online=False,
                    reason="graceful_shutdown",
                )
                info = self._client.publish(
                    self.topic_status_online, payload=json.dumps(offline), qos=1, retain=True
                )
                info.wait_for_publish(timeout=1.0)
            self._client.disconnect()
            self._client.loop_stop()
        except Exception:
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MqttBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
