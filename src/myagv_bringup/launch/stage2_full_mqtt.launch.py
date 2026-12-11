"""
Launch File Tahap 2 (Full MQTT — Jetson Nano / BibitLive):
Menjalankan stack navigasi lengkap + mqtt_bridge_node:
  1. motor_bridge_node (C++ /dev/ttyAMA2 protokol 6-byte + watchdog 500 ms)
  2. line_vision_node  (C++ USB Webcam 1 garis + ArUco DICT_4X4_50)
  3. mission_fsm_node  (Python Peta 2x2 Vertikal + Dijkstra + PID + FSM, mode MQTT_CONTROLLED)
  4. mqtt_bridge_node  (Python paho-mqtt, LWT, dedup 100 msg_id, fail-safe SAFE_STOP, E-Stop < 100 ms)
  5. front_camera_node (Opsional: CSI ov5647 via camera_ros, aktifkan dengan enable_front_camera:=true)

Contoh jalankan saat Jetson belum ada (langsung ke Mosquitto lokal/BibitLive):
  ros2 launch myagv_bringup stage2_full_mqtt.launch.py \
      broker_host:=10.185.145.100 topic_prefix:=screenhouse/1/agv/myagv_01
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    motor_cfg = os.path.join(
        get_package_share_directory("myagv_motor_bridge"), "config", "motor_params.yaml"
    )
    vision_cfg = os.path.join(
        get_package_share_directory("myagv_line_vision"), "config", "vision_params.yaml"
    )
    fsm_cfg = os.path.join(
        get_package_share_directory("myagv_mission_fsm"), "config", "fsm_params.yaml"
    )
    map_cfg = os.path.join(
        get_package_share_directory("myagv_mission_fsm"), "config", "map_2x2.yaml"
    )
    mqtt_cfg = os.path.join(
        get_package_share_directory("myagv_mqtt_bridge"), "config", "mqtt_params.yaml"
    )
    front_cam_launch = os.path.join(
        get_package_share_directory("myagv_bringup"), "launch", "front_camera.launch.py"
    )

    enable_front_cam_arg = DeclareLaunchArgument("enable_front_camera", default_value="false")
    turn_mode_arg = DeclareLaunchArgument("turn_completion_mode", default_value="TIMED_BENCH_TEST")
    debug_snap_arg = DeclareLaunchArgument("debug_snapshot_path", default_value="")
    control_mode_arg = DeclareLaunchArgument("control_mode", default_value="MQTT_CONTROLLED")
    broker_host_arg = DeclareLaunchArgument("broker_host", default_value="192.168.50.1")
    broker_port_arg = DeclareLaunchArgument("broker_port", default_value="1883")
    topic_prefix_arg = DeclareLaunchArgument("topic_prefix", default_value="screenhouse/agv/myagv_01")
    screenhouse_id_arg = DeclareLaunchArgument("screenhouse_id", default_value="1")

    motor_node = Node(
        package="myagv_motor_bridge",
        executable="motor_bridge_node",
        name="motor_bridge_node",
        output="screen",
        parameters=[motor_cfg],
    )

    vision_node = Node(
        package="myagv_line_vision",
        executable="line_vision_node",
        name="line_vision_node",
        output="screen",
        parameters=[
            vision_cfg,
            {"debug_snapshot_path": LaunchConfiguration("debug_snapshot_path")},
        ],
    )

    fsm_node = Node(
        package="myagv_mission_fsm",
        executable="mission_fsm_node",
        name="mission_fsm_node",
        output="screen",
        parameters=[
            fsm_cfg,
            {
                "map_file": map_cfg,
                "control_mode": LaunchConfiguration("control_mode"),
                "turn_completion_mode": LaunchConfiguration("turn_completion_mode"),
            },
        ],
    )

    mqtt_node = Node(
        package="myagv_mqtt_bridge",
        executable="mqtt_bridge_node",
        name="mqtt_bridge_node",
        output="screen",
        parameters=[
            mqtt_cfg,
            {
                "broker_host": LaunchConfiguration("broker_host"),
                "broker_port": LaunchConfiguration("broker_port"),
                "topic_prefix": LaunchConfiguration("topic_prefix"),
                "screenhouse_id": LaunchConfiguration("screenhouse_id"),
            },
        ],
    )

    front_cam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(front_cam_launch),
        condition=IfCondition(LaunchConfiguration("enable_front_camera")),
    )

    return LaunchDescription([
        enable_front_cam_arg,
        turn_mode_arg,
        debug_snap_arg,
        control_mode_arg,
        broker_host_arg,
        broker_port_arg,
        topic_prefix_arg,
        screenhouse_id_arg,
        motor_node,
        vision_node,
        fsm_node,
        mqtt_node,
        front_cam,
    ])
