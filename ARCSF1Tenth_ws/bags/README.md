# Recordings (rosbag2)

Bags are saved in this folder (`ARCSF1Tenth_ws/bags/`). The bag files are ignored by git (see `.gitignore`).

```
cd ARCSF1Tenth_ws/bags
./record_yhom.sh yhom_run1     # yhom (Frenet) controller
./record_non.sh  non_run1      # non (kinodynamic RRT) controller
```

Start the recorder first, then launch the controller. Stop with Ctrl-C. Without a name the run is named
`yhom_<date>_<time>` / `non_<date>_<time>`. Both scripts use ROS_DOMAIN_ID 127 and zstd compression.

For a fair comparison use the same track, start pose, obstacle position and `speed_scale`, and 3 or more runs each.

Play back: `ros2 bag play bags/<run>`, inspect: `ros2 bag info bags/<run>`.

## Replay in RViz

```
ros2 launch arcsf1tenth_bringup replay.launch.py bag:=yhom_run1 track:=lab2_track
ros2 launch arcsf1tenth_bringup replay.launch.py bag:=non_run1 track:=lab2_track rate:=0.5 loop:=true
```

Starts the bag player (with its clock), the saved map of the track (the map is not recorded), and the car's RViz
config on ROS_DOMAIN_ID 55 (so it never mixes with a live car on 127). Pause: `ros2 service call
/rosbag2_player/toggle_paused rosbag2_interfaces/srv/TogglePaused` (with ROS_DOMAIN_ID=55).
