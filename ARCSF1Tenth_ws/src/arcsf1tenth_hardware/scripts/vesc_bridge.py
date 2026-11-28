#!/usr/bin/python3
"""Bridge: AckermannDriveStamped drive (speed in m/s) -> /vesc/cmd (Int32 motor RPM).

motor_rpm = speed / (2*pi*wheel_radius) * 60 * gear_ratio
The command is forced to 0 if no drive message arrives within cmd_timeout (dead-man stop).
"""
import math

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Int32


class VescBridge(Node):
    def __init__(self):
        super().__init__('vesc_bridge')
        self.declare_parameter('drive_topic', '/arcsf1tenth/drive')
        self.declare_parameter('wheel_radius', 0.0594)   # [m]
        self.declare_parameter('gear_ratio', 29.5)       # motor : wheel (same as PaYae vesc_velocity.py)
        self.declare_parameter('max_speed', 2.0)         # [m/s] safety clamp
        self.declare_parameter('cmd_timeout', 0.5)       # [s] no drive msg -> stop
        self.declare_parameter('rate', 50.0)             # [Hz]

        self.r = float(self.get_parameter('wheel_radius').value)
        self.gear = float(self.get_parameter('gear_ratio').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.timeout = float(self.get_parameter('cmd_timeout').value)
        drive_topic = self.get_parameter('drive_topic').value

        self.speed = 0.0
        self.last_msg = None
        self.pub = self.create_publisher(Int32, '/vesc/cmd', 10)
        self.create_subscription(AckermannDriveStamped, drive_topic, self._cb, 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._tick)
        self.get_logger().info(
            f'Bridging {drive_topic} -> /vesc/cmd (r={self.r} m, gear={self.gear}, max {self.max_speed} m/s)')

    def _cb(self, msg):
        self.speed = max(-self.max_speed, min(self.max_speed, msg.drive.speed))
        self.last_msg = self.get_clock().now()

    def _tick(self):
        stale = (self.last_msg is None
                 or (self.get_clock().now() - self.last_msg).nanoseconds * 1e-9 > self.timeout)
        speed = 0.0 if stale else self.speed
        out = Int32()
        out.data = int(speed / (2.0 * math.pi * self.r) * 60.0 * self.gear)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = VescBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Int32(data=0))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
