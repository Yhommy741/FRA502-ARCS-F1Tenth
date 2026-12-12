# FRA502-ARCS-F1Tenth

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white">
  <img src="https://img.shields.io/badge/Gazebo-Harmonic-orange?style=for-the-badge">
  <img src="https://img.shields.io/badge/Python-3.12-3776AB?style=for-the-badge&logo=python&logoColor=white">
  <img src="https://img.shields.io/badge/Platform-F1TENTH-red?style=for-the-badge">
  <img src="https://img.shields.io/badge/Planner-Frenet_Optimal-brightgreen?style=for-the-badge">
  <img src="https://img.shields.io/badge/Planner-Kinodynamic_RRT-blueviolet?style=for-the-badge">
  <a href="https://github.com/pboon09/carver_f1tenth"><img src="https://img.shields.io/badge/Based_on-carver__f1tenth-555?style=for-the-badge&logo=github"></a>
</p>

![F1Tenth: autonomous racing 1/10 RC car with static obstacle avoidance](materials/cover.png)

This project is delivered for the course **FRA502 Advanced Robotics Control with ROS 2 Simulation**.
It continues development from [pboon09/carver_f1tenth](https://github.com/pboon09/carver_f1tenth/tree/main).

| Student ID | Name |
|---|---|
| 67340500044 | SAYOMPOO THONGNUEAPAD |
| 67340500055 | PAKORN BUANGAM |

## Contents

1. [Project scope](#project-scope)
2. [Demo videos](#demo-videos)
3. [Packages](#packages-arcsf1tenth_wssrc)
4. [Install and build](#install-and-build)
5. [Usage](#usage)

   | [💻 1. Simulation](#-1-simulation) | [🚗 2. Real car](#-2-real-car) |
   |---|---|
   | [🔧 Preparation](#-preparation-map-and-centerline) | [🔧 Preparation](#-preparation-map-and-centerline-1) |
   | [🎮 A: Teleop](#-mode-a-teleop) | [🎮 A: Teleop](#-mode-a-teleop-1) |
   | [🧱 B: Wall follower](#-mode-b-wall-follower-no-map-needed) | [🧱 B: Wall follower](#-mode-b-wall-follower-no-map-needed-1) |
   | [🟢 C: Frenet](#-mode-c-optimal-trajectory-in-frenet-frame) | [🟢 C: Frenet](#-mode-c-optimal-trajectory-in-frenet-frame-1) |
   | [🟣 D: Kinodynamic RRT](#-mode-d-kinodynamic-rrt) | [🟣 D: Kinodynamic RRT](#-mode-d-kinodynamic-rrt-1) |
   | | [📊 Record and analyse](#-record-and-analyse-a-run-optional) |

6. [Config](#config)
7. [How it works](#how-it-works)
   - [Robot description](#robot-description)
   - [State estimation, mapping and localization](#state-estimation-mapping-and-localization)
   - [Raceline generation](#raceline-generation)
   - [Controllers](#controllers)
   - [Obstacle avoidance planners](#obstacle-avoidance-planners)
8. Documents
   - [FRENET.md](FRENET.md): Optimal Trajectory in Frenet Frame (equations)
   - [KINODYNAMIC_RRT.md](KINODYNAMIC_RRT.md): Kinodynamic RRT (equations)
   - [ANALYSIS.md](ANALYSIS.md): real-car comparison results

## Project scope

1. **State estimation:** IMU + wheel odometry → `robot_localization` EKF (`odom → base_footprint`).
2. **SLAM:** lidar scan + EKF odometry → Cartographer map.
3. **Localization:** AMCL on the saved map (`map → odom`).
4. **Simulation:** Gazebo Harmonic to test controllers and planners; obstacles spawned by clicking in RViz.
5. **Real-car comparison** of two obstacle-avoidance planners in the same scenario, with the same Pure Pursuit controller:
   - **Optimal Trajectory in Frenet Frame**: see [FRENET.md](FRENET.md)
   - **Kinodynamic RRT**: see [KINODYNAMIC_RRT.md](KINODYNAMIC_RRT.md)
   - Results: see [ANALYSIS.md](ANALYSIS.md)

![ROS 2 software architecture](materials/architecture.png)

## Demo videos

Click a thumbnail to open the video.

| | Mapping | Optimal Trajectory in Frenet Frame | Kinodynamic RRT |
|---|---|---|---|
| **Simulation** | [![](materials/video_sim_mapping.jpg)](videos/sim_mapping.mp4) | [![](materials/video_sim_frenet.jpg)](videos/sim_frenet.mp4) | [![](materials/video_sim_kinodynamic_rrt.jpg)](videos/sim_kinodynamic_rrt.mp4) |
| **Real car** | [![](materials/video_real_mapping.jpg)](videos/real_mapping.mp4) | [![](materials/video_real_frenet_frame.jpg)](videos/real_frenet_frame.mp4) | [![](materials/video_real_kinodynamic_rrt.jpg)](videos/real_kinodynamic_rrt.mp4) |

## Packages (`ARCSF1Tenth_ws/src`)

| Package | Contents |
|---|---|
| `arcsf1tenth_applications` | State machines, obstacle spawner |
| `arcsf1tenth_bringup` | Launch files, RViz configs |
| `arcsf1tenth_control` | Pure Pursuit, wall follower |
| `arcsf1tenth_description` | URDF, `vehicle.yaml` (geometry, limits), `sensors.yaml` |
| `arcsf1tenth_gazebo` | Gazebo bridge, simulated sensors and drive |
| `arcsf1tenth_hardware` | Real hardware driver interface |
| `arcsf1tenth_interfaces` | Messages `FrenetState`, `Trajectory`, `Obstacle(Array)`; service `PlanAvoidance` |
| `arcsf1tenth_localization` | IMU filter (ZUPT), EKF / Cartographer / AMCL configs, map saving |
| `arcsf1tenth_planning` | Raceline generation, Frenet frame, obstacle detection, Frenet and RRT planners |
| `arcsf1tenth_teleop` | Keyboard and joystick teleop |
| `arcsf1tenth_tracks` | F1TENTH tracks and our lab tracks (maps, centerlines) |

## Install and build

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-ackermann-msgs \
    ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-robot-localization ros-jazzy-cartographer-ros \
    ros-jazzy-nav2-amcl ros-jazzy-nav2-map-server ros-jazzy-nav2-lifecycle-manager ros-jazzy-joy \
    python3-opencv python3-scipy python3-matplotlib
```

```bash
cd ARCSF1Tenth_ws
colcon build
source install/setup.bash
```

## Usage

> **Every new terminal** first runs the setup line shown at the top of its part.
> Run only **one** mode at a time: all of them publish `drive`.

---

### 💻 1. Simulation

**Setup (every terminal)**
```bash
cd ARCSF1Tenth_ws && source install/setup.bash
```

#### 🔧 Preparation: map and centerline

Only needed for **Frenet** and **RRT**. Do it once per track.

`<map_name>` can be any Gazebo track:
`austin`, `berlin`, `brands_hatch`, `budapest`, `catalunya`, `hockenheim`, `ims`, `levine`, `melbourne`, `mexico_city`, `montreal`, `monza`, `moscow_raceway`, `nuerburgring`, `oschersleben`, `sakhir`, `sao_paulo`, `sepang`, `shanghai`, `silverstone`, `skirk`, `sochi`, `spa`, `spielberg`, `stata_basement`, `vegas`, `yas_marina`, `zandvoort`.
`austin` and `oschersleben` already have a map and a centerline, so for them you can skip this.

- **Step 1 · Terminal 1:** simulation in mapping mode
  ```bash
  ros2 launch arcsf1tenth_bringup simulation.launch.py track:=<map_name> slam:=mapping
  ```

- **Step 2 · Terminal 2:** drive one full loop slowly, ending at the start
  ```bash
  ros2 run arcsf1tenth_teleop keyboard.py
  ```

- **Step 3 · Terminal 3:** save the map while mapping still runs
  ```bash
  ros2 run arcsf1tenth_localization save_map.py <map_name>
  ```

- **Step 4 · Terminal 3:** generate the centerline
  ```bash
  ros2 run arcsf1tenth_planning generate_raceline.py <map_name> --show
  colcon build --packages-select arcsf1tenth_tracks
  ```

<details><summary>Simulation launch arguments</summary>

| Argument | Default | Meaning |
|---|---|---|
| `track` | `empty` | Track folder in `arcsf1tenth_tracks` |
| `namespace` | `arcsf1tenth` | Topic / TF prefix |
| `slam` | `off` | `off`, `mapping` (Cartographer) or `localization` (AMCL) |
| `slam_map` | `<map_name>/maps/sim/cartographer_map.yaml` | Map for `slam:=localization` |
| `ekf_config` | `arcsf1tenth_localization/config/ekf.yaml` | EKF tuning |
| `follow_camera` | `true` | Gazebo camera follows the car |

</details>

#### 🎮 Mode A: Teleop

- **Terminal 1:** simulation
  ```bash
  ros2 launch arcsf1tenth_bringup simulation.launch.py track:=<map_name>
  ```

- **Terminal 2:** keyboard: `w`/`s` speed, `a`/`d` steer, `space` stop
  ```bash
  ros2 run arcsf1tenth_teleop keyboard.py
  ```

- **or Terminal 2:** Flydigi joystick (Xbox mode): hold `LB` to drive
  ```bash
  ros2 launch arcsf1tenth_teleop joy_teleop.launch.py
  ```

#### 🧱 Mode B: Wall follower (no map needed)

- **Terminal 1:** simulation
  ```bash
  ros2 launch arcsf1tenth_bringup simulation.launch.py track:=<map_name>
  ```

- **Terminal 2:** wall follower (`side:=left` or `side:=right`)
  ```bash
  ros2 launch arcsf1tenth_control wall_follow.launch.py side:=left
  ```

#### 🟢 Mode C: Optimal Trajectory in Frenet Frame

- **Terminal 1:** simulation with AMCL localization
  ```bash
  ros2 launch arcsf1tenth_bringup simulation.launch.py track:=<map_name> slam:=localization
  ```

- **Terminal 2:** Frenet planner + Pure Pursuit (the car starts driving)
  ```bash
  ros2 launch arcsf1tenth_bringup yhom_controller.launch.py track:=<map_name>
  ```

- **RViz:** pick **Publish Point** (`P`) and click on the track in front of the car to add obstacles.
  The car switches from GLOBAL to AVOID and drives around them.
- **Reset:** remove all obstacles
  ```bash
  ros2 service call /arcsf1tenth/clear_obstacles std_srvs/srv/Trigger
  ```

📄 Algorithm: [FRENET.md](FRENET.md)

#### 🟣 Mode D: Kinodynamic RRT

- **Terminal 1:** simulation with AMCL localization
  ```bash
  ros2 launch arcsf1tenth_bringup simulation.launch.py track:=<map_name> slam:=localization
  ```

- **Terminal 2:** RRT planner + Pure Pursuit (the car starts driving)
  ```bash
  ros2 launch arcsf1tenth_bringup non_controller.launch.py track:=<map_name>
  ```

- **RViz:** pick **Publish Point** (`P`) and click on the track in front of the car to add obstacles.
  The car switches from GLOBAL to AVOID and drives around them.
- **Reset:** remove all obstacles
  ```bash
  ros2 service call /arcsf1tenth/clear_obstacles std_srvs/srv/Trigger
  ```

📄 Algorithm: [KINODYNAMIC_RRT.md](KINODYNAMIC_RRT.md)

---

### 🚗 2. Real car

**Setup (every terminal):** the car runs on ROS domain 127.
```bash
cd ARCSF1Tenth_ws && source install/setup.bash
export ROS_DOMAIN_ID=127
```

#### 🔧 Preparation: map and centerline

Only needed for **Frenet** and **RRT**. Do it once per track.

`<map_name>` is a folder in `arcsf1tenth_tracks/lab_tracks/`: `lab1_track` or `lab2_track`, or a new folder with a `track.yaml`.
Both lab tracks already have a map and a centerline, so for them you can skip this.

- **Step 1 · Terminal 1:** drivers + EKF + Cartographer
  ```bash
  ros2 launch arcsf1tenth_bringup real.launch.py track:=<map_name> slam:=mapping
  ```

- **Step 2 · Terminal 2:** drive one full loop slowly, ending at the start
  ```bash
  ros2 run arcsf1tenth_teleop keyboard.py
  ```

- **Step 3 · Terminal 3:** save the map while mapping still runs
  ```bash
  ros2 run arcsf1tenth_localization save_map.py <map_name>
  ```

- **Step 4 · Terminal 3:** generate the centerline from the real map file
  ```bash
  ros2 run arcsf1tenth_planning generate_raceline.py src/arcsf1tenth_tracks/lab_tracks/<map_name>/maps/real/cartographer_map.yaml --show
  colcon build --packages-select arcsf1tenth_tracks
  ```

#### 🎮 Mode A: Teleop

- **Terminal 1:** drivers + EKF
  ```bash
  ros2 launch arcsf1tenth_bringup real.launch.py
  ```

- **Terminal 2:** keyboard: `w`/`s` speed, `a`/`d` steer, `space` stop
  ```bash
  ros2 run arcsf1tenth_teleop keyboard.py
  ```

- **or Terminal 2:** Flydigi joystick (Xbox mode): hold `LB` to drive
  ```bash
  ros2 launch arcsf1tenth_teleop joy_teleop.launch.py
  ```

#### 🧱 Mode B: Wall follower (no map needed)

- **Terminal 1:** drivers + EKF
  ```bash
  ros2 launch arcsf1tenth_bringup real.launch.py
  ```

- **Terminal 2:** wall follower
  ```bash
  ros2 launch arcsf1tenth_control wall_follow.launch.py side:=left use_sim_time:=false
  ```

#### 🟢 Mode C: Optimal Trajectory in Frenet Frame

- **Terminal 1:** drivers + EKF + AMCL
  ```bash
  ros2 launch arcsf1tenth_bringup real.launch.py track:=<map_name> slam:=localization
  ```

- **Terminal 2:** Frenet planner + Pure Pursuit
  ```bash
  ros2 launch arcsf1tenth_bringup yhom_controller.launch.py track:=<map_name> use_sim_time:=false
  ```

#### 🟣 Mode D: Kinodynamic RRT

- **Terminal 1:** drivers + EKF + AMCL
  ```bash
  ros2 launch arcsf1tenth_bringup real.launch.py track:=<map_name> slam:=localization
  ```

- **Terminal 2:** RRT planner + Pure Pursuit
  ```bash
  ros2 launch arcsf1tenth_bringup non_controller.launch.py track:=<map_name> use_sim_time:=false
  ```

#### 📊 Record and analyse a run (optional)

- **Before Mode C / D:** start the recorder, then stop it with `Ctrl-C` after the run
  ```bash
  cd bags && ./record_yhom.sh yhom_run1     # Frenet run
  cd bags && ./record_non.sh non_run1       # RRT run (use one of the two)
  ```

- **After the runs:** from the repository root, writes plots to `analysis/` (see [ANALYSIS.md](ANALYSIS.md))
  ```bash
  source /opt/ros/jazzy/setup.bash && source ARCSF1Tenth_ws/install/setup.bash
  python3 analysis/analyze_runs.py yhom_run1 non_run1
  ```

## Config

All tuning files are in `ARCSF1Tenth_ws/src/<package>/config/`. After editing, run `colcon build` (or build with `--symlink-install` once).

| Area | File | What it sets | Used by |
|---|---|---|---|
| **🚗 Vehicle** | [`vehicle.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_description/config/vehicle.yaml) | Wheelbase, steering / speed / acceleration limits, footprint | all planners and controllers |
|  | [`sensors.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_description/config/sensors.yaml) | IMU (BNO055) and lidar (RPLidar C1) settings | robot description, simulation |
|  | [`bridge.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_gazebo/config/bridge.yaml) | Gazebo ↔ ROS topic bridge | simulation |
| **📍 State estimation and SLAM** | [`imu_filter.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_localization/config/imu_filter.yaml) | Gyro bias calibration and ZUPT | `imu_filter` |
|  | [`ekf.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_localization/config/ekf.yaml) | EKF inputs and noise (wheel odometry + IMU) | `robot_localization` EKF |
|  | [`cartographer_2d.lua`](ARCSF1Tenth_ws/src/arcsf1tenth_localization/config/cartographer_2d.lua) | Cartographer 2D mapping | `slam:=mapping` |
|  | [`amcl.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_localization/config/amcl.yaml) | AMCL particle filter | `slam:=localization` |
| **🎯 Controllers** | [`pure_pursuit.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_control/config/pure_pursuit.yaml) | Lookahead, speed limits, `speed_scale`, safety stop | Pure Pursuit (shared by both planners) |
|  | [`wall_follow.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_control/config/wall_follow.yaml) | PID gains, desired distance, speed | wall follower |
| **🟢 Optimal Trajectory in Frenet Frame** | [`frenet.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_planning/config/frenet.yaml) | Frenet frame (`frenet`) and lidar obstacle detection (`obstacle_detector`) | `yhom_controller` |
|  | [`yhom_planner.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_planning/config/yhom_planner.yaml) | Horizon, maneuver lengths, margins, cost weights | `yhom_local_planner` |
|  | [`yhom_state_machine.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_applications/config/yhom_state_machine.yaml) | Trigger distance, return conditions, braking | `yhom_state_machine` |
| **🟣 Kinodynamic RRT** | [`non_rrt.yaml`](ARCSF1Tenth_ws/src/arcsf1tenth_planning/config/non_rrt.yaml) | Obstacle detection, state machine and RRT (one section per node) | `non_controller` |
| **🖥 Visualization** | [`simulation.rviz`](ARCSF1Tenth_ws/src/arcsf1tenth_bringup/config/simulation.rviz) | RViz view for simulation and the real car | `simulation.launch.py`, `real.launch.py` |
|  | [`display.rviz`](ARCSF1Tenth_ws/src/arcsf1tenth_bringup/config/display.rviz) | RViz view for the robot model | `display.launch.py` |

Track data (maps, centerlines, start pose) lives in `arcsf1tenth_tracks/<group>/<map_name>/` (`track.yaml`, `maps/sim/`, `maps/real/`).

## How it works

### Robot description

| Model and TF tree | Frames |
|---|---|
| ![](materials/robot_model_tf.png) | ![](materials/robot_frames.png) |

### State estimation, mapping and localization

![State estimation pipeline](materials/state_estimation_pipeline.png)

| ZUPT (gyro bias) | Bicycle model | EKF |
|---|---|---|
| ![](materials/zupt.png) | ![](materials/bicycle_model.png) | ![](materials/ekf.png) |

![Mapping and localization](materials/mapping_localization.png)

### Raceline generation

| 1. Load map | 2. Remove noise | 3. Thinning | 4. Shortest path |
|---|---|---|---|
| ![](materials/raceline_1_load_map.png) | ![](materials/raceline_2_remove_noise.png) | ![](materials/raceline_3_thinning.png) | ![](materials/raceline_4_shortest_path.png) |

| 5. Spline | 6. Curvature | 7. Speed profile |
|---|---|---|
| ![](materials/raceline_5_spline.png) | ![](materials/raceline_6_curvature.png) | ![](materials/raceline_7_speed_profile.png) |

### Controllers

| Wall follower | Pure Pursuit pipeline | Pure Pursuit controller |
|---|---|---|
| ![](materials/wall_follower.png) | ![](materials/pure_pursuit_pipeline.png) | ![](materials/pure_pursuit_controller.png) |

### Obstacle avoidance planners

| Planner | Idea | Details |
|---|---|---|
| **Optimal Trajectory in Frenet Frame** (`yhom_controller`) | Samples quintic lateral offsets $d(s)$ along the centerline at a fixed rate. Keeps the feasible one with the lowest cost. | [FRENET.md](FRENET.md) |
| **Kinodynamic RRT** (`non_controller`) | When the path ahead is blocked, grows a tree of drivable steering primitives (bicycle model) to a goal past the obstacle. | [KINODYNAMIC_RRT.md](KINODYNAMIC_RRT.md) |

Both use a GLOBAL / AVOID / BLOCKED state machine and the same Pure Pursuit controller. The real-car comparison is in [ANALYSIS.md](ANALYSIS.md).
