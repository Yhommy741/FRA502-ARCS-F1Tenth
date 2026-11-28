"""VESC motor bringup for the real car keyboard testing.

Starts the VESC serial driver (/vesc/cmd RPM -> VESC, publishes /vesc/state) and
vesc_bridge (drive m/s -> /vesc/cmd). Runs on ROS domain 127 like firmware_bringup.

Usage:
  ros2 launch arcsf1tenth_hardware vesc.launch.py
  ros2 launch arcsf1tenth_hardware vesc.launch.py serial_port:=/dev/ttyACM2 gear_ratio:=29.5
Then (domain 127):  ros2 run arcsf1tenth_teleop keyboard.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '127'),

        DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM2',
                              description='VESC serial port (ChibiOS virtual COM)'),
        DeclareLaunchArgument('baudrate', default_value='230400'),
        DeclareLaunchArgument('drive_topic', default_value='/arcsf1tenth/drive'),
        DeclareLaunchArgument('wheel_radius', default_value='0.0594'),
        DeclareLaunchArgument('gear_ratio', default_value='29.5',
                              description='motor : wheel reduction'),
        DeclareLaunchArgument('max_speed', default_value='2.0',
                              description='speed clamp [m/s]'),

        Node(
            package='arcsf1tenth_hardware',
            executable='vesc_node.py',
            name='vesc_node',
            output='screen',
            parameters=[{
                'serial_port': LaunchConfiguration('serial_port'),
                'baudrate': LaunchConfiguration('baudrate'),
            }],
        ),
        Node(
            package='arcsf1tenth_hardware',
            executable='vesc_bridge.py',
            name='vesc_bridge',
            output='screen',
            parameters=[{
                'drive_topic': LaunchConfiguration('drive_topic'),
                'wheel_radius': LaunchConfiguration('wheel_radius'),
                'gear_ratio': LaunchConfiguration('gear_ratio'),
                'max_speed': LaunchConfiguration('max_speed'),
            }],
        ),
    ])
