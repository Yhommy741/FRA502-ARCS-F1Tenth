#!/bin/bash
# Record the topics for the non (kinodynamic RRT) controller into this folder.
# Usage: ./record_non.sh [run_name]      (default: non_<date>_<time>)
# Start it BEFORE non_controller.launch.py so latched topics are captured. Stop with Ctrl-C.
cd "$(dirname "$0")" || exit 1
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=127
NAME="${1:-non_$(date +%Y%m%d_%H%M%S)}"
ns=/arcsf1tenth
exec ros2 bag record -o "$NAME" --compression-mode file --compression-format zstd \
  $ns/drive $ns/odometry/estimated $ns/odometry/wheel $ns/amcl_pose $ns/scan $ns/rrt/obstacle_points \
  $ns/global_trajectory $ns/global_path $ns/track_bounds $ns/imu/filtered \
  $ns/rrt/state $ns/rrt/state_marker $ns/rrt/trajectory $ns/rrt/path $ns/rrt/goal \
  /steering_angle /vesc/cmd /vesc/state /tf /tf_static
