#!/bin/bash
# Record the topics for the yhom (Frenet) controller into this folder.
# Usage: ./record_yhom.sh [run_name]      (default: yhom_<date>_<time>)
# Start it BEFORE yhom_controller.launch.py so latched topics are captured. Stop with Ctrl-C.
cd "$(dirname "$0")" || exit 1
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=127
NAME="${1:-yhom_$(date +%Y%m%d_%H%M%S)}"
ns=/arcsf1tenth
exec ros2 bag record -o "$NAME" --compression-mode file --compression-format zstd \
  $ns/drive $ns/odometry/estimated $ns/odometry/wheel $ns/amcl_pose $ns/scan $ns/obstacles \
  $ns/global_trajectory $ns/global_path $ns/track_bounds $ns/imu/filtered \
  $ns/frenet/state $ns/frenet/mode $ns/frenet/mode_marker $ns/frenet/local_trajectory $ns/frenet/local_path $ns/frenet/trajectory $ns/obstacles/markers \
  /steering_angle /vesc/cmd /vesc/state /tf /tf_static
