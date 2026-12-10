"""Real car hardware bringup: steering (micro-ROS + bridge) and motor (VESC + bridge) in one launch.

  drive (AckermannDriveStamped) -> steering_bridge -> /steering_angle -> micro-ROS agent -> STM32 servo
                                -> vesc_bridge     -> /vesc/cmd (RPM) -> vesc_node -> VESC motor

Both MCUs use ROS domain 127, so everything here runs on 127. Run the teleop with the same domain:
  ROS_DOMAIN_ID=127 ros2 run arcsf1tenth_teleop keyboard.py

Usage:
  ros2 launch arcsf1tenth_hardware hardware.launch.py
  ros2 launch arcsf1tenth_hardware hardware.launch.py steering_port:=/dev/ttyACM0 vesc_port:=/dev/ttyACM2
Ports default to /dev/serial/by-id/... so they survive ttyACM renumbering.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BY_ID = '/dev/serial/by-id/'


def generate_launch_description():
    # wheel_radius (and the other car dimensions) come from vehicle.yaml, shared with the simulation
    vehicle_config = os.path.join(get_package_share_directory('arcsf1tenth_description'), 'config', 'vehicle.yaml')
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '127'),

        DeclareLaunchArgument('steering_port', default_value=BY_ID + 'usb-STMicroelectronics_STLINK-V3_002800283032511737333436-if02',
                              description='Serial port of the STM32 steering MCU (ST-Link VCP)'),
        DeclareLaunchArgument('vesc_port', default_value=BY_ID + 'usb-STMicroelectronics_ChibiOS_RT_Virtual_COM_Port_304-if00',
                              description='Serial port of the VESC (ChibiOS virtual COM)'),
        DeclareLaunchArgument('vesc_baudrate', default_value='230400'),
        DeclareLaunchArgument('drive_topic', default_value='/arcsf1tenth/drive',
                              description='AckermannDriveStamped topic from teleop/planner'),
        DeclareLaunchArgument('steering_sign', default_value='-1.0',
                              description='-1.0 flips left/right steering, 1.0 = no flip'),
        DeclareLaunchArgument('gear_ratio', default_value='29.5', description='motor : wheel reduction'),
        DeclareLaunchArgument('max_speed', default_value='2.0', description='speed clamp [m/s]'),

        # ---- steering
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            arguments=['serial', '--dev', LaunchConfiguration('steering_port'), '-b', '115200'],
            output='screen',
        ),
        Node(
            package='arcsf1tenth_hardware',
            executable='steering_bridge.py',
            name='steering_bridge',
            output='screen',
            parameters=[{
                'drive_topic': LaunchConfiguration('drive_topic'),
                'steering_sign': LaunchConfiguration('steering_sign'),
            }],
        ),

        # ---- motor
        Node(
            package='arcsf1tenth_hardware',
            executable='vesc_node.py',
            name='vesc_node',
            output='screen',
            parameters=[{
                'serial_port': LaunchConfiguration('vesc_port'),
                'baudrate': LaunchConfiguration('vesc_baudrate'),
            }],
        ),
        Node(
            package='arcsf1tenth_hardware',
            executable='vesc_bridge.py',
            name='vesc_bridge',
            output='screen',
            parameters=[vehicle_config, {
                'drive_topic': LaunchConfiguration('drive_topic'),
                'gear_ratio': LaunchConfiguration('gear_ratio'),
                'max_speed': LaunchConfiguration('max_speed'),
            }],
        ),
    ])
