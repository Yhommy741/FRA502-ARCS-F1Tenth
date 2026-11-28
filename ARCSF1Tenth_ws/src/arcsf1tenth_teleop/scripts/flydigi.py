#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import Joy


HELP = """
ARCS F1Tenth Flydigi joystick teleop (needs: ros2 run joy joy_node)
-------------------------------------------------------------------
   hold LB          : enable driving (release = STOP)
   left stick  up/down    : speed (forward / reverse)
   right stick left/right : steering
   Ctrl-C : quit
"""


class FlydigiTeleop(Node):
    # Set up the node: joystick mapping, limits and the joy -> drive pub/sub.
    def __init__(self):
        super().__init__('flydigi_teleop')

        # Parameters
        # Run by hand (not from the launch file), so it can't see the launch 'namespace'
        # argument: for another namespace use -p drive_topic:=/<namespace>/drive
        self.declare_parameter('drive_topic', '/arcsf1tenth/drive')
        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('max_speed', 2.0)              # [m/s] at full stick
        self.declare_parameter('max_steering_angle', 0.5236)  # [rad] at full stick
        # Flydigi in Xbox mode (joy_node): axes 0 LX, 1 LY, 3 RX (left/up = +); button 4 LB
        self.declare_parameter('speed_axis', 1)
        self.declare_parameter('steering_axis', 3)
        self.declare_parameter('enable_button', 4)
        self.declare_parameter('joy_timeout', 0.5)            # [s] no joy message this long = STOP
        self.declare_parameter('rate', 20.0)                  # [Hz] publish rate

        self.max_speed = self.get_parameter('max_speed').value
        self.max_steer = self.get_parameter('max_steering_angle').value
        self.speed_axis = self.get_parameter('speed_axis').value
        self.steering_axis = self.get_parameter('steering_axis').value
        self.enable_button = self.get_parameter('enable_button').value
        self.joy_timeout = self.get_parameter('joy_timeout').value

        drive_topic = self.get_parameter('drive_topic').value
        joy_topic = self.get_parameter('joy_topic').value

        # Variables
        self.speed = 0.0
        self.steering_angle = 0.0
        self.last_joy_time = None

        # Publishers
        self.drive_pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)

        # Subscribers
        self.create_subscription(Joy, joy_topic, self.joy_callback, 10)

        # Timers
        self.create_timer(1.0 / self.get_parameter('rate').value, self.timer_callback)

        # On Start
        self.get_logger().info(HELP)

    # Turn the stick positions into speed and steering, only while LB is held.
    def joy_callback(self, msg):
        self.last_joy_time = self.get_clock().now()
        enabled = len(msg.buttons) > self.enable_button and msg.buttons[self.enable_button] == 1
        if enabled:
            self.speed = msg.axes[self.speed_axis] * self.max_speed
            self.steering_angle = msg.axes[self.steering_axis] * self.max_steer
        else:
            self.speed = 0.0
            self.steering_angle = 0.0

    # Publish at a fixed rate; stop if the joystick went silent (disconnected, joy_node died).
    def timer_callback(self):
        if self.last_joy_time is None or \
                (self.get_clock().now() - self.last_joy_time).nanoseconds * 1e-9 > self.joy_timeout:
            self.speed = 0.0
            self.steering_angle = 0.0
        self.publish()

    # Publish the current speed and steering angle as a drive command.
    def publish(self):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.speed = self.speed
        msg.drive.steering_angle = self.steering_angle
        self.drive_pub.publish(msg)


# Run the node and stop the car on exit.
def main(args=None):
    # No rclpy signal handler: Ctrl-C must not shut ROS down before the stop below is published
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = FlydigiTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Always leave the car stopped
        node.speed = 0.0
        node.steering_angle = 0.0
        node.publish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
