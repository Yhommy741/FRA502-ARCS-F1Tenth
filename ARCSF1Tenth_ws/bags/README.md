# Recordings (rosbag2)

```
cd ARCSF1Tenth_ws/bags
./record_yhom.sh yhom_run1     # yhom (Frenet) controller
./record_non.sh  non_run1      # non (kinodynamic RRT) controller
```

## Replay in RViz

```
ros2 launch arcsf1tenth_bringup replay.launch.py bag:=yhom_run1 track:=lab2_track
ros2 launch arcsf1tenth_bringup replay.launch.py bag:=non_run1 track:=lab2_track rate:=0.5 loop:=true
```
