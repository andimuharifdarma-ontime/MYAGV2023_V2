#!/usr/bin/env python3
"""
Uji Gerak Aman Fase 1.1 untuk motor_bridge_node (/dev/ttyAMA2 protokol 6-byte + watchdog 500 ms).
Kecepatan rendah (0.10 m/s linear, 0.35 rad/s angular), 1.0 detik per arah + jeda 1.5 detik uji watchdog.
"""

import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from myagv_interfaces.msg import EstopCmd


class SafeMotorTester(Node):
    def __init__(self):
        super().__init__("safe_motor_tester")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.estop_pub = self.create_publisher(EstopCmd, "/agv/estop_cmd", 10)

    def send_vel_for(self, label: str, vx: float, vy: float, wz: float, duration_s: float = 1.0):
        print(f"[TEST] {label:22s} | vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f} ({duration_s:.1f}s)", flush=True)
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz
        t_end = time.monotonic() + duration_s
        while time.monotonic() < t_end:
            self.cmd_pub.publish(msg)
            time.sleep(0.05)  # 20 Hz

    def wait_watchdog_stop(self, pause_s: float = 1.5):
        print(f"       -> Berhenti kirim /cmd_vel ({pause_s:.1f}s) — roda HARUS mati < 0.5s via watchdog!", flush=True)
        time.sleep(pause_s)

    def test_estop_latch(self):
        print("[TEST] E-STOP LATCH           | kirim vx=+0.10 lalu picu /agv/estop_cmd STOP", flush=True)
        self.send_vel_for("  (pre-estop maju)", 0.10, 0.0, 0.0, 0.4)
        estop = EstopCmd()
        estop.msg_id = "safe-test-estop-1"
        estop.action = "STOP"
        estop.reason = "fase11_safe_test"
        self.estop_pub.publish(estop)
        print("       -> E-STOP dikirim! Kirim /cmd_vel lagi 0.6s — roda HARUS TETAP DIAM terkunci!", flush=True)
        self.send_vel_for("  (blocked by estop)", 0.10, 0.0, 0.0, 0.6)
        reset = EstopCmd()
        reset.msg_id = "safe-test-reset-1"
        reset.action = "RESET"
        reset.reason = "fase11_test_done"
        self.estop_pub.publish(reset)
        time.sleep(0.3)
        print("[DONE] Semua langkah uji motor aman selesai.", flush=True)


def main():
    rclpy.init()
    node = SafeMotorTester()
    time.sleep(1.0)  # tunggu discovery subscriber motor_bridge_node

    try:
        node.send_vel_for("1. MAJU", 0.10, 0.0, 0.0, 1.0)
        node.wait_watchdog_stop(1.5)

        node.send_vel_for("2. MUNDUR", -0.10, 0.0, 0.0, 1.0)
        node.wait_watchdog_stop(1.5)

        node.send_vel_for("3. STRAFE KIRI", 0.0, 0.10, 0.0, 1.0)
        node.wait_watchdog_stop(1.5)

        node.send_vel_for("4. STRAFE KANAN", 0.0, -0.10, 0.0, 1.0)
        node.wait_watchdog_stop(1.5)

        node.send_vel_for("5. PUTAR KIRI (CCW)", 0.0, 0.0, 0.35, 1.0)
        node.wait_watchdog_stop(1.5)

        node.test_estop_latch()
    finally:
        # Pastikan kirim explicit zero Twist sebelum keluar
        node.cmd_pub.publish(Twist())
        time.sleep(0.1)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
