"""Firmware bringup for real car keyboard testing.

Starts the micro-ROS agent (STM32 steering MCU) and a bridge node that
converts AckermannDriveStamped → std_msgs/Float32 for the firmware.

The STM32 firmware uses ROS domain 127, so all nodes here run on domain 127.
Run keyboard.py with the same domain:
  ROS_DOMAIN_ID=127 ros2 run arcsf1tenth_teleop keyboard.py

Usage:
  ros2 launch arcsf1tenth_bringup firmware_bringup.launch.py
  ros2 launch arcsf1tenth_bringup firmware_bringup.launch.py serial_port:=/dev/ttyUSB0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # STM32 firmware uses domain 127
        SetEnvironmentVariable('ROS_DOMAIN_ID', '127'),

        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyACM0',
            description='Serial port connected to the STM32 steering MCU',
        ),
        DeclareLaunchArgument(
            'drive_topic',
            default_value='/arcsf1tenth/drive',
            description='AckermannDriveStamped topic from teleop/planner',
        ),

        # micro-ROS agent: bridges STM32 steering_node <-> ROS2
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            arguments=['serial', '--dev', LaunchConfiguration('serial_port'), '-b', '115200'],
            output='screen',
        ),

        # Bridge: AckermannDriveStamped drive -> std_msgs/Float32 /steering_angle
        Node(
            package='arcsf1tenth_hardware',
            executable='steering_bridge.py',
            name='steering_bridge',
            output='screen',
            parameters=[{'drive_topic': LaunchConfiguration('drive_topic')}],
        ),
    ])
