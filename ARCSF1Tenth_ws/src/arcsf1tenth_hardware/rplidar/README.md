RPLidar C1 driver, merged from Slamtec's rplidar_ros (ROS 2) with this car's `flip_x_axis` patch.
Built as the `rplidar_node` executable of arcsf1tenth_hardware (sources: rplidar_node.cpp + sdk/).
Run: ros2 run arcsf1tenth_hardware rplidar_node   (started by arcsf1tenth_bringup real.launch.py)
udev_scripts/: optional /dev/rplidar rules (create_udev_rules.sh).
