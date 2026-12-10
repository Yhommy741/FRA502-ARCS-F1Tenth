"""Replay a recorded rosbag in RViz: bag player + saved map + the car's RViz config, in one command.

  ros2 launch arcsf1tenth_bringup replay.launch.py bag:=yhom_run1 track:=lab2_track
  ros2 launch arcsf1tenth_bringup replay.launch.py bag:=non_run1 track:=lab2_track rate:=0.5 loop:=true

bag    run name in ARCSF1Tenth_ws/bags/ (see record_yhom.sh / record_non.sh), or a full path
track  track folder in arcsf1tenth_tracks: its saved map (maps/real, else maps/sim) is shown
       (the map is not recorded in the bag). Empty = no map.
rate   playback speed (0.5 = half speed)        loop  repeat the bag (true | false)
domain ROS_DOMAIN_ID for the replay (default 55, so it never mixes with a live car on 127)

Uses the clock from the bag (use_sim_time). Pause / resume:
  ros2 service call /rosbag2_player/toggle_paused rosbag2_interfaces/srv/TogglePaused
Only topics that were recorded can be shown: scan, TF, amcl_pose, odometry, map (from track).
"""

import glob
import os
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def find_bag(bag):
    """Full path of a bag: as given, or a run name in <workspace>/bags/."""
    if not bag:
        raise RuntimeError('Give bag:=<run name or path>, e.g. bag:=yhom_run1')
    candidates = [os.path.expanduser(bag)]
    workspace = os.path.dirname(os.path.dirname(get_package_prefix('arcsf1tenth_bringup')))
    candidates.append(os.path.join(workspace, 'bags', bag))
    for path in candidates:
        if os.path.isdir(path) or os.path.isfile(path):
            return os.path.abspath(path)
    raise RuntimeError(f"Bag '{bag}' not found. Tried: {', '.join(candidates)}")


def find_map(track):
    """Saved map yaml of a track (real map first), or None if no track is given."""
    if not track:
        return None
    tracks_pkg = get_package_share_directory('arcsf1tenth_tracks')
    matches = glob.glob(os.path.join(tracks_pkg, '*', track, 'track.yaml'))
    if not matches:
        raise RuntimeError(f"Track '{track}' not found in arcsf1tenth_tracks")
    for kind in ('real', 'sim'):
        for name in ('cartographer_map.yaml', 'map.yaml'):
            path = os.path.join(os.path.dirname(matches[0]), 'maps', kind, name)
            if os.path.isfile(path):
                return path
    raise RuntimeError(f"Track '{track}' has no saved map in maps/real or maps/sim")


def rviz_config(namespace):
    """The car's RViz config (simulation.rviz) with the namespace filled in and map as fixed frame."""
    bringup = get_package_share_directory('arcsf1tenth_bringup')
    with open(os.path.join(bringup, 'config', 'simulation.rviz')) as f:
        text = f.read()
    prefix = f'{namespace}/' if namespace else ''
    text = (text.replace('/arcsf1tenth/', f'/{prefix}').replace('arcsf1tenth/', prefix)
                .replace('arcsf1tenth', namespace))
    text = text.replace('Fixed Frame: world', f'Fixed Frame: {prefix}map')
    path = os.path.join(tempfile.gettempdir(), f'{namespace or "root"}_replay.rviz')
    with open(path, 'w') as f:
        f.write(text)
    return path


def launch_setup(context):
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    prefix = f'{namespace}/' if namespace else ''
    bag = find_bag(LaunchConfiguration('bag').perform(context))
    map_yaml = find_map(LaunchConfiguration('track').perform(context))
    sim = {'use_sim_time': True}

    play = ['ros2', 'bag', 'play', bag, '--clock', '--rate', LaunchConfiguration('rate').perform(context)]
    if LaunchConfiguration('loop').perform(context).lower() == 'true':
        play.append('--loop')

    xacro_file = os.path.join(get_package_share_directory('arcsf1tenth_description'), 'urdf', 'f1tenth.urdf.xacro')
    actions = [
        ExecuteProcess(cmd=play, output='screen'),
        # robot model only (TF comes from the bag)
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=namespace,
             parameters=[{'robot_description': ParameterValue(Command(['xacro ', xacro_file]), value_type=str),
                          'frame_prefix': prefix, **sim}]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', rviz_config(namespace), '-f', f'{prefix}map'], parameters=[sim],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]
    if map_yaml:
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='map_server', namespace=namespace,
                 output='screen', parameters=[{**sim, 'yaml_filename': map_yaml, 'topic_name': 'map',
                                               'frame_id': f'{prefix}map'}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_replay', namespace=namespace, output='screen',
                 parameters=[{**sim, 'autostart': True, 'node_names': ['map_server']}]),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', default_value='', description='Run name in ARCSF1Tenth_ws/bags/ or a path'),
        DeclareLaunchArgument('track', default_value='', description='Track folder whose saved map is shown'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Playback speed'),
        DeclareLaunchArgument('loop', default_value='false', description='Repeat the bag'),
        DeclareLaunchArgument('namespace', default_value='arcsf1tenth', description='Robot namespace in the bag'),
        DeclareLaunchArgument('domain', default_value='55', description='ROS_DOMAIN_ID of the replay'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain')),
        OpaqueFunction(function=launch_setup),
    ])
