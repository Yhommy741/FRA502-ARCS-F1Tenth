#!/usr/bin/python3
"""VESC wheel odometry for the EKF: /vesc/state (motor RPM) + drive (steering) -> odometry/wheel.

Same message as gazebo_wheel_odometry in simulation (nav_msgs/Odometry, only the twist is used):
  twist.linear.x  = motor_rpm / gear_ratio * 2*pi*wheel_radius / 60
  twist.linear.y  = 0 (tight covariance: no sideways motion)
  twist.angular.z = v * tan(steering) / wheelbase   (steering = last commanded angle, no encoder)
No TF is broadcast: the EKF owns odom -> base_footprint. Nothing is published while /vesc/state is
stale (VESC unplugged), so the EKF never sees a false "speed = 0".
"""
import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState


class VescWheelOdometry(Node):
    def __init__(self):
        super().__init__('vesc_wheel_odometry')
        self.declare_parameter('wheel_radius', 0.0594)    # [m]  same as vesc_bridge
        self.declare_parameter('gear_ratio', 29.5)        # motor : wheel, same as vesc_bridge
        self.declare_parameter('wheelbase', 0.300)        # [m]  vehicle.yaml
        self.declare_parameter('max_steering_angle', 0.4189)  # [rad] clamp of the command
        self.declare_parameter('speed_std', 0.05)         # [m/s]   twist covariance (sim values)
        self.declare_parameter('yaw_rate_std', 0.05)      # [rad/s]
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('state_topic', '/vesc/state')
        self.declare_parameter('drive_topic', 'drive')
        self.declare_parameter('state_timeout', 0.5)      # [s] older /vesc/state = no output
        self.declare_parameter('cmd_timeout', 0.5)        # [s] older drive = steering 0
        self.declare_parameter('rate', 50.0)              # [Hz]

        p = lambda n: self.get_parameter(n).value
        self.r = float(p('wheel_radius'))
        self.gear = float(p('gear_ratio'))
        self.L = float(p('wheelbase'))
        self.max_steer = float(p('max_steering_angle'))
        self.speed_var = float(p('speed_std')) ** 2
        self.yaw_var = float(p('yaw_rate_std')) ** 2
        self.odom_frame = p('odom_frame')
        self.base_frame = p('base_frame')
        self.state_timeout = float(p('state_timeout'))
        self.cmd_timeout = float(p('cmd_timeout'))

        self.rpm = 0.0
        self.steer = 0.0
        self.last_state = None
        self.last_cmd = None

        self.pub = self.create_publisher(Odometry, 'odometry/wheel', 10)
        self.create_subscription(JointState, p('state_topic'), self.state_cb, 10)
        self.create_subscription(AckermannDriveStamped, p('drive_topic'), self.drive_cb, 10)
        self.create_timer(1.0 / float(p('rate')), self.tick)
        self.get_logger().info(
            f'vesc_wheel_odometry: r={self.r} m, gear={self.gear}, L={self.L} m '
            f'-> {self.get_namespace().rstrip("/")}/odometry/wheel')

    def state_cb(self, msg):
        # vesc_node: name[0] == 'rpm', position[0] = motor RPM
        if msg.name and msg.position and msg.name[0] == 'rpm':
            self.rpm = float(msg.position[0])
            self.last_state = self.get_clock().now()

    def drive_cb(self, msg):
        # Command BEFORE steering_bridge's servo mirror (steering_sign), so left stays +yaw
        self.steer = max(-self.max_steer, min(self.max_steer, msg.drive.steering_angle))
        self.last_cmd = self.get_clock().now()

    def age(self, stamp):
        return float('inf') if stamp is None else (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def tick(self):
        if self.age(self.last_state) > self.state_timeout:
            return
        steer = self.steer if self.age(self.last_cmd) <= self.cmd_timeout else 0.0
        speed = self.rpm / self.gear * 2.0 * math.pi * self.r / 60.0
        yaw_rate = speed * math.tan(steer) / self.L

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.orientation.w = 1.0  # pose unused (EKF uses the twist only)
        msg.twist.twist.linear.x = speed
        msg.twist.twist.angular.z = yaw_rate
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = self.speed_var, 1e-6, self.yaw_var
        for i in (14, 21, 28):
            cov[i] = 1e6
        msg.twist.covariance = cov
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VescWheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
