"""
Launch File Tahap 1 (Standalone):
Menjalankan stack navigasi lengkap myAGV 2023 tanpa memerlukan Jetson Nano / MQTT:
  1. motor_bridge_node (C++ /dev/ttyAMA2 protokol 6-byte + watchdog 500 ms)
  2. line_vision_node  (C++ USB Webcam 1 garis + ArUco DICT_4X4_50)
  3. mission_fsm_node  (Python Peta 2x2 Vertikal + Dijkstra + PID + FSM)
  4. front_camera_node (Opsional: CSI ov5647 via camera_ros, aktifkan dengan enable_front_camera:=true)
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
    front_cam_launch = os.path.join(
        get_package_share_directory("myagv_bringup"), "launch", "front_camera.launch.py"
    )

    enable_front_cam_arg = DeclareLaunchArgument("enable_front_camera", default_value="false")
    turn_mode_arg = DeclareLaunchArgument("turn_completion_mode", default_value="TIMED_BENCH_TEST")
    debug_snap_arg = DeclareLaunchArgument("debug_snapshot_path", default_value="")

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
                "turn_completion_mode": LaunchConfiguration("turn_completion_mode"),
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
        motor_node,
        vision_node,
        fsm_node,
        front_cam,
    ])
