"""
Isolated Front Camera Launch (CSI ov5647 via camera_ros ONLY — Hard Constraint #2).
- DILARANG akses CSI ov5647 via v4l2 / v4l2_camera / cv2.VideoCapture.
- DILARANG menyentuh GPIO21.
- Resolusi dibatasi <= 640x480 agar CPU Raspberry Pi 4 tetap ringan.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Pin eksplisit ke sensor CSI ov5647 agar camera_ros TIDAK pernah mengambil USB Webcam (32e6:9221)
    camera_arg = DeclareLaunchArgument(
        "camera",
        default_value="/base/soc/i2c0mux/i2c@1/ov5647@36",
    )
    width_arg = DeclareLaunchArgument("width", default_value="640")
    height_arg = DeclareLaunchArgument("height", default_value="480")

    front_camera_node = Node(
        package="camera_ros",
        executable="camera_node",
        name="front_camera_node",
        namespace="front_camera",
        output="screen",
        respawn=False,  # Terisolasi: kegagalan kamera depan tidak mengganggu navigasi
        parameters=[
            {
                "camera": LaunchConfiguration("camera"),
                "width": LaunchConfiguration("width"),
                "height": LaunchConfiguration("height"),
                "format": "RGB888",
            }
        ],
    )

    return LaunchDescription([
        camera_arg,
        width_arg,
        height_arg,
        front_camera_node,
    ])
