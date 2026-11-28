from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='arcsf1tenth',
            description='Robot namespace: publishes /<namespace>/joy and /<namespace>/drive',
        ),

        # Controller -> joy (sensor_msgs/Joy)
        Node(
            package='joy',
            executable='joy_node',
            namespace=namespace,
            output='screen',
        ),

        # joy -> drive (AckermannDriveStamped). Relative topics resolve in the namespace.
        Node(
            package='arcsf1tenth_teleop',
            executable='flydigi.py',
            namespace=namespace,
            output='screen',
            parameters=[{'joy_topic': 'joy', 'drive_topic': 'drive'}],
        ),
    ])
