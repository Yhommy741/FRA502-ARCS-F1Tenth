#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Float32


class SteeringBridge(Node):
    def __init__(self):
        super().__init__('steering_bridge')
        self.declare_parameter('drive_topic', '/arcsf1tenth/drive')
        # Servo is mounted mirrored: -1.0 flips left/right (use 1.0 for no flip)
        self.declare_parameter('steering_sign', -1.0)
        self.sign = float(self.get_parameter('steering_sign').value)
        drive_topic = self.get_parameter('drive_topic').value
        self.pub = self.create_publisher(Float32, '/steering_angle', 10)
        self.sub = self.create_subscription(
            AckermannDriveStamped, drive_topic, self._cb, 10)
        self.get_logger().info(f'Bridging {drive_topic} -> /steering_angle')

    def _cb(self, msg):
        out = Float32()
        out.data = self.sign * msg.drive.steering_angle
        self.pub.publish(out)


def main():
    rclpy.init()
    node = SteeringBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
