"""Real car bringup (TEMPLATE): drivers + EKF + Cartographer (mapping) / AMCL (localization), no Gazebo.

Same interfaces as the simulation, so EKF, SLAM, planning and control run unchanged:
  scan                  sensor_msgs/LaserScan     lidar driver          (sim: gazebo_lidar)
  imu                   sensor_msgs/Imu           IMU driver            (sim: gazebo_imu)
  odometry/wheel        nav_msgs/Odometry         VESC wheel odometry   (sim: gazebo_wheel_odometry)
  drive                 AckermannDriveStamped     -> VESC + steering MCU (sim: gazebo_drive)
TF: <ns>/map -> <ns>/odom (Cartographer / AMCL) -> <ns>/base_footprint (EKF) -> <ns>/base_link -> sensors.
No 'world' frame on the real car.

Steering (micro-ROS) + motor (VESC) come from arcsf1tenth_hardware/hardware.launch.py, which runs
the whole launch on ROS_DOMAIN_ID 127 (the MCUs' domain). Lidar (RPLidar), IMU (BNO055) and VESC wheel odometry are started below.

Usage:
  ros2 launch arcsf1tenth_bringup real.launch.py                                  # hardware + EKF only
  ros2 launch arcsf1tenth_bringup real.launch.py teleop:=true                     # + joystick teleop
  ros2 launch arcsf1tenth_bringup real.launch.py hardware:=false                  # no motor/steering drivers
  ros2 launch arcsf1tenth_bringup real.launch.py track:=lab_track slam:=mapping
  ros2 launch arcsf1tenth_bringup real.launch.py track:=lab_track slam:=localization
Real maps are saved in <track>/maps/real/ (separate from the simulation maps in maps/sim/).
"""

import glob
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


USE_SIM_TIME = False  # real car: wall clock


def find_track_dir(track):
    """Track folder in arcsf1tenth_tracks, or None if no track is given."""
    if not track:
        return None
    tracks_pkg = get_package_share_directory('arcsf1tenth_tracks')
    matches = glob.glob(os.path.join(tracks_pkg, '*', track, 'track.yaml'))
    if not matches:
        available = sorted(
            os.path.basename(os.path.dirname(p))
            for p in glob.glob(os.path.join(tracks_pkg, '*', '*', 'track.yaml'))
        )
        raise RuntimeError(f"Track '{track}' not found. Available: {', '.join(available)}")
    return os.path.dirname(matches[0])


def namespaced_rviz_config(template, namespace):
    """RViz cannot read launch arguments: copy the config with 'arcsf1tenth' replaced by the namespace."""
    with open(template) as f:
        text = f.read()
    prefix = f'{namespace}/' if namespace else ''
    text = (text.replace('/arcsf1tenth/', f'/{prefix}')
                .replace('arcsf1tenth/', prefix)
                .replace('arcsf1tenth', namespace))
    # The real car has no 'world' frame (the sim config's Fixed Frame): use the map frame
    text = text.replace('Fixed Frame: world', f'Fixed Frame: {prefix}map')
    path = os.path.join(tempfile.gettempdir(), f'{namespace or "root"}_real_{os.path.basename(template)}')
    with open(path, 'w') as f:
        f.write(text)
    return path


def namespaced_cartographer_configs(config_dir, namespace):
    """Lua cannot read launch arguments: copy the Cartographer configs with the namespace filled in."""
    prefix = f'{namespace}/' if namespace else ''
    out_dir = os.path.join(tempfile.gettempdir(), f'{namespace or "root"}_cartographer')
    os.makedirs(out_dir, exist_ok=True)
    for name in glob.glob(os.path.join(config_dir, 'cartographer_*.lua')):
        with open(name) as f:
            text = f.read().replace('"arcsf1tenth/', f'"{prefix}')
        with open(os.path.join(out_dir, os.path.basename(name)), 'w') as f:
            f.write(text)
    return out_dir


def launch_setup(context):
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    prefix = f'{namespace}/' if namespace else ''  # TF frames: <namespace>/<link>
    track = LaunchConfiguration('track').perform(context)
    use_ekf = LaunchConfiguration('use_ekf').perform(context).lower() == 'true'
    use_imu = LaunchConfiguration('use_imu').perform(context).lower() == 'true'
    slam = LaunchConfiguration('slam').perform(context).lower()
    slam_map = LaunchConfiguration('slam_map').perform(context)
    if slam not in ('off', 'mapping', 'localization'):
        raise RuntimeError(f"slam must be off, mapping or localization, got '{slam}'")
    track_dir = find_track_dir(track)

    description_pkg = get_package_share_directory('arcsf1tenth_description')
    bringup_pkg = get_package_share_directory('arcsf1tenth_bringup')
    localization_pkg = get_package_share_directory('arcsf1tenth_localization')

    xacro_file = os.path.join(description_pkg, 'urdf', 'f1tenth.urdf.xacro')  # robot model only, no Gazebo plugins
    vehicle_config = os.path.join(description_pkg, 'config', 'vehicle.yaml')  # noqa: F841  (for the drivers below)
    sensors_config = os.path.join(description_pkg, 'config', 'sensors.yaml')  # noqa: F841  (for the drivers below)
    imu_filter_config = os.path.join(localization_pkg, 'config', 'imu_filter.yaml')
    ekf_config = LaunchConfiguration('ekf_config').perform(context) or os.path.join(localization_pkg, 'config', 'ekf.yaml')
    if not os.path.isfile(ekf_config):
        raise RuntimeError(f"ekf_config file not found: '{ekf_config}'")
    rviz_config = namespaced_rviz_config(os.path.join(bringup_pkg, 'config', 'simulation.rviz'), namespace)

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    actions = []

    # Hardware (steering micro-ROS agent + VESC). First, because it sets ROS_DOMAIN_ID=127
    # for everything launched after it.
    if LaunchConfiguration('hardware').perform(context).lower() == 'true':
        hardware_launch = os.path.join(get_package_share_directory('arcsf1tenth_hardware'),
                                       'launch', 'hardware.launch.py')
        # steering_port / vesc_port / ... given on the command line reach hardware.launch.py as is
        # (launch arguments are global); do NOT redeclare them here, an empty default would win.
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(hardware_launch),
            launch_arguments={'drive_topic': f'/{prefix}drive'}.items()))

    # Joystick teleop: joy -> /<ns>/drive
    if LaunchConfiguration('teleop').perform(context).lower() == 'true':
        teleop_launch = os.path.join(get_package_share_directory('arcsf1tenth_teleop'),
                                     'launch', 'joy_teleop.launch.py')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(teleop_launch),
            launch_arguments={'namespace': namespace}.items()))

    actions += [
        # Robot model TF: base_footprint -> base_link -> lidar, imu, wheels
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'frame_prefix': prefix,
                'use_sim_time': USE_SIM_TIME,
            }],
        ),
        # The real car has no wheel/steering joint encoders: publish them at 0 so the
        # wheel TFs exist. TODO: replace with real joint states if the MCU reports steering.
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            namespace=namespace,
            parameters=[{'use_sim_time': USE_SIM_TIME}],
        ),

        # ------------------------------------------------------------------ drivers
        # Lidar: RPLidar C1 (arcsf1tenth_hardware/rplidar) -> scan, frame <ns>/lidar.
        # flip_x_axis: this car's scan comes out rotated 180 deg without it.
        Node(
            package='arcsf1tenth_hardware',
            executable='rplidar_node',
            name='rplidar_node',
            namespace=namespace,
            output='screen',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('lidar_port').perform(context),
                'serial_baudrate': 460800,
                'frame_id': f'{prefix}lidar',
                'inverted': False,
                'angle_compensate': True,
                'scan_mode': 'Standard',
                'flip_x_axis': True,
            }],
            condition=IfCondition(LaunchConfiguration('lidar')),
        ),

        # IMU: BNO055 USB stick -> imu (remapped from the node's imu/data), frame <ns>/imu.
        # Covariances are filled in by imu_filter (EKF branch below).
        # VESC + steering MCU are started by hardware.launch.py (above).
        # Wheel odometry: /vesc/state (RPM) + drive (steering) -> odometry/wheel (EKF input).
        Node(
            package='arcsf1tenth_hardware',
            executable='vesc_wheel_odometry.py',
            namespace=namespace,
            output='screen',
            parameters=[{
                'wheel_radius': 0.0594,  # same as hardware.launch.py / vesc_bridge
                'gear_ratio': 29.5,
                'wheelbase': 0.300,
                'max_steering_angle': 0.4189,
                'odom_frame': f'{prefix}odom',
                'base_frame': f'{prefix}base_footprint',
                'drive_topic': f'/{prefix}drive',
            }],
            condition=IfCondition(LaunchConfiguration('hardware')),
        ),

        Node(
            package='arcsf1tenth_hardware',
            executable='bno055_usb_stick_node.py',
            namespace=namespace,
            output='screen',
            parameters=[{'port': LaunchConfiguration('imu_port').perform(context),
                         'frame_id': f'{prefix}imu'}],
            remappings=[('imu/data', 'imu')],
            condition=IfCondition(LaunchConfiguration('bno055')),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', rviz_config, '-f', f'{prefix}map'],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ]

    # ------------------------------------- mapping (Cartographer) / localization (AMCL)
    if slam == 'off':
        # No SLAM: map = odom (no drift correction)
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom',
            arguments=['--frame-id', f'{prefix}map', '--child-frame-id', f'{prefix}odom'],
        ))
    elif slam == 'localization':
        # AMCL particle filter on the saved map IMAGE: corrects map -> odom, never redraws
        # the map (Cartographer only builds it). Map frame = the Cartographer map frame:
        # origin = where mapping started = the track start pose, so the car starts at 0 0 0.
        if not slam_map:
            if track_dir is None:
                raise RuntimeError('slam:=localization needs track:=<name> or slam_map:=<map.yaml>')
            slam_map = os.path.join(track_dir, 'maps', 'real', 'cartographer_map.yaml')
        elif not slam_map.endswith('.yaml'):
            slam_map = os.path.splitext(slam_map)[0] + '.yaml'  # accept the map stem
        if not os.path.isfile(slam_map):
            raise RuntimeError(
                f"No saved map '{slam_map}'. Build one with slam:=mapping and save_map.py, "
                'or pass slam_map:=<map.yaml>')
        actions += [
            # saved map image -> map topic (latched, fixed)
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                namespace=namespace,
                output='screen',
                parameters=[{
                    'use_sim_time': USE_SIM_TIME,
                    'yaml_filename': slam_map,
                    'topic_name': 'map',
                    'frame_id': f'{prefix}map',
                }],
            ),
            # scan + odom TF + map -> TF map -> odom, amcl_pose (tuning: config/amcl.yaml)
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                namespace=namespace,
                output='screen',
                parameters=[os.path.join(localization_pkg, 'config', 'amcl.yaml'), {
                    'use_sim_time': USE_SIM_TIME,
                    'global_frame_id': f'{prefix}map',
                    'odom_frame_id': f'{prefix}odom',
                    'base_frame_id': f'{prefix}base_footprint',
                    'scan_topic': 'scan',
                    'map_topic': 'map',
                    # start pose = map origin (where mapping started)
                    'set_initial_pose': True,
                    'initial_pose.x': 0.0,
                    'initial_pose.y': 0.0,
                    'initial_pose.z': 0.0,
                    'initial_pose.yaw': 0.0,
                }],
            ),
            # Nav2 nodes are lifecycle nodes: this configures + activates them
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                namespace=namespace,
                output='screen',
                parameters=[{
                    'use_sim_time': USE_SIM_TIME,
                    'autostart': True,
                    'node_names': ['map_server', 'amcl'],
                }],
            ),
        ]
    else:
        # slam:=mapping: Cartographer builds the map (save with save_map.py)
        config_dir = namespaced_cartographer_configs(os.path.join(localization_pkg, 'config'), namespace)
        arguments = ['-configuration_directory', config_dir]
        arguments += ['-configuration_basename', 'cartographer_2d.lua']
        actions += [
            # scan -> scan/slam: "no return" (inf) beams become range_max, so Cartographer
            # marks free space along them (cartographer_2d.lua max_range / missing_data_ray_length)
            Node(
                package='arcsf1tenth_localization',
                executable='scan_for_slam.py',
                namespace=namespace,
                output='screen',
                parameters=[{'use_sim_time': USE_SIM_TIME}],
            ),
            Node(
                package='cartographer_ros',
                executable='cartographer_node',
                namespace=namespace,
                output='screen',
                arguments=arguments,
                remappings=[('odom', 'odometry/estimated'), ('scan', 'scan/slam')],
                parameters=[{'use_sim_time': USE_SIM_TIME}],
            ),
            Node(
                package='cartographer_ros',
                executable='cartographer_occupancy_grid_node',
                namespace=namespace,
                output='screen',
                arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
                parameters=[{'use_sim_time': USE_SIM_TIME}],
            ),
        ]

    # ------------------------------------------------------------------------ EKF
    if use_ekf:
        ekf_overrides = {
            'use_sim_time': USE_SIM_TIME,
            'map_frame': f'{prefix}map',
            'odom_frame': f'{prefix}odom',
            'base_link_frame': f'{prefix}base_footprint',
            'world_frame': f'{prefix}odom',
        }
        if not use_imu:
            ekf_overrides['imu0_config'] = [False] * 15
        actions += [
            # IMU preprocessing (startup calibration + ZUPT gyro bias): imu -> imu/filtered.
            # Real car: also remove suspension tilt and filter BNO055 spikes/noise.
            Node(
                package='arcsf1tenth_localization',
                executable='imu_filter.py',
                namespace=namespace,
                output='screen',
                parameters=[imu_filter_config, {
                    'use_sim_time': USE_SIM_TIME,
                    'project_to_horizontal': True,
                    'gyro_median_window': 3,
                    'gyro_ma_window': 5,
                }],
            ),
            # robot_localization EKF: odometry/wheel + imu -> odometry/estimated + odom TF
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf',  # so the launch overrides beat the node params in ekf.yaml
                namespace=namespace,
                output='screen',
                parameters=[ekf_config, ekf_overrides],
                remappings=[('odometry/filtered', 'odometry/estimated')],
            ),
        ]

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='arcsf1tenth',
            description='Robot namespace: topics /<namespace>/..., TF frames <namespace>/...',
        ),
        DeclareLaunchArgument(
            'track',
            default_value='',
            description='Track folder in arcsf1tenth_tracks; real maps are in <track>/maps/real/',
        ),
        DeclareLaunchArgument(
            'use_ekf',
            default_value='true',
            description='Run the robot_localization EKF (odometry/estimated + odom TF)',
        ),
        DeclareLaunchArgument(
            'use_imu',
            default_value='true',
            description='Fuse IMU yaw rate in the EKF (false = wheel odometry only)',
        ),
        DeclareLaunchArgument(
            'ekf_config',
            default_value='',
            description='EKF parameter file (default: arcsf1tenth_localization/config/ekf.yaml)',
        ),
        DeclareLaunchArgument(
            'slam',
            default_value='off',
            description='off | mapping (Cartographer builds a new map) | localization (AMCL on a saved map)',
        ),
        DeclareLaunchArgument(
            'slam_map',
            default_value='',
            description='Saved map yaml for slam:=localization (AMCL) '
                        '(default: <track>/maps/real/cartographer_map.yaml)',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz (false when running headless on the car computer)',
        ),

        DeclareLaunchArgument(
            'hardware',
            default_value='true',
            description='Start steering (micro-ROS) + VESC drivers (arcsf1tenth_hardware/hardware.launch.py)',
        ),
        DeclareLaunchArgument(
            'teleop',
            default_value='false',
            description='Start joystick teleop (arcsf1tenth_teleop/joy_teleop.launch.py)',
        ),
        DeclareLaunchArgument(
            'lidar',
            default_value='true',
            description='Start the RPLidar C1 driver (arcsf1tenth_hardware rplidar_node)',
        ),
        DeclareLaunchArgument(
            'lidar_port',
            default_value='/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_0608fbe61e0bee118aca4502f59e3369-if00-port0',
            description='RPLidar serial port',
        ),
        DeclareLaunchArgument(
            'bno055',
            default_value='true',
            description='Start the BNO055 USB stick IMU driver',
        ),
        DeclareLaunchArgument(
            'imu_port',
            default_value='/dev/BNO_Stick',
            description='BNO055 USB stick serial port (udev symlink)',
        ),

        OpaqueFunction(function=launch_setup),
    ])
