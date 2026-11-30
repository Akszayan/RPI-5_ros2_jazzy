# YDLIDAR X2 — Real-Time ROS 2 Jazzy SLAM & Costmap Setup

A lightweight, real-time 2D SLAM and Nav2 Costmap workspace for the **YDLIDAR X2**, designed for both **Raspberry Pi 5 (Wi-Fi / Ethernet)** and **direct USB** handheld or mobile robot mapping on **Ubuntu 24.04 + ROS 2 Jazzy**.

## Features
- **Low-Latency Wi-Fi Streaming:** `ydlidar_ros2_driver` publishes `/scan` with `KeepLast(1)` + `BestEffort` + `Volatile` QoS (no head-of-line blocking or retransmission stalls).
- **Event-Driven Laser Odometry:** `rf2o_laser_odometry` runs locally on the workstation, computing `odom → base_link` immediately on each incoming `/scan` (~3 ms) without wheel encoders.
- **Crisp 2D SLAM (`slam_toolbox`):** `0.03 m/px` resolution tuned for handheld & indoor mapping.
- **Dual Nav2 Costmaps (`nav2_costmap_2d`):** Live `global_costmap` and rolling `local_costmap` (`4 m × 4 m`), toggleable in RViz2.
- **Clean Trajectory & RViz2 View:** `trajectory_path_publisher` (`/robot_path`) + `slam_costmap_view.rviz` (`QT_QPA_PLATFORM=xcb` for Wayland stability).

---

## Workspace Structure

```text
YDLiDARX2_setup/
├── start_rpi5_ydlidar.sh                  # Launches YDLIDAR X2 driver on RPi 5 over Wi-Fi/Ethernet SSH
├── .gitignore
├── README.md
└── src/
    ├── ydlidar_ros2_driver/               # YDLIDAR X2 ROS 2 driver (BestEffort KeepLast(1), 100 Hz poll)
    ├── rf2o_laser_odometry/               # Event-driven 2D laser odometry (odom -> base_link)
    └── ydlidar_x2_mapping/
        ├── config/
        │   ├── slam_toolbox_params.yaml   # slam_toolbox parameters (0.03 m/px)
        │   ├── nav2_costmap_2d_params.yaml# global_costmap + local_costmap parameters
        │   └── slam_costmap_view.rviz     # RViz2 layout (/map, /scan, /robot_path, costmaps, TF)
        ├── launch/
        │   ├── slam_mapping_remote.launch.py  # Workstation launch (RF2O + SLAM + Costmaps + RViz2)
        │   └── slam_mapping_local.launch.py   # All-in-one local USB launch (includes ydlidar_ros2_driver)
        ├── scripts/
        │   └── trajectory_path_publisher.py   # Publishes /robot_path in map frame
        └── maps/                              # Saved .pgm / .yaml maps
```

---

## Build

```bash
cd ~/rpi5_ws/YDLiDARX2_setup
source /opt/ros/jazzy/setup.bash
CMAKE_PREFIX_PATH="$HOME/.local:$CMAKE_PREFIX_PATH" colcon build --parallel-workers 4
```

---

## Usage

### Mode A: Raspberry Pi 5 over Wi-Fi / Ethernet

1. **Terminal 1 — Raspberry Pi 5 (SSH):**
   ```bash
   ssh akszayan@10.211.10.86
   ros2 launch ydlidar_ros2_driver ydlidar_launch.py
   ```
   *(Or run `./start_rpi5_ydlidar.sh` from your laptop.)*

2. **Terminal 2 — Local Laptop:**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/rpi5_ws/YDLiDARX2_setup/install/setup.bash
   ros2 launch ydlidar_x2_mapping slam_mapping_remote.launch.py
   ```

### Mode B: YDLIDAR X2 Plugged Directly into Local Laptop

```bash
source /opt/ros/jazzy/setup.bash
source ~/rpi5_ws/YDLiDARX2_setup/install/setup.bash
ros2 launch ydlidar_x2_mapping slam_mapping_local.launch.py
```

---

## Saving a Map

While mapping is running:
```bash
source /opt/ros/jazzy/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/rpi5_ws/YDLiDARX2_setup/src/ydlidar_x2_mapping/maps/my_map
```

---

## Topics & TF Tree
- **TF:** `map → odom → base_link → laser_frame`
- **Topics:** `/scan` (`sensor_msgs/LaserScan`), `/odom_rf2o` (`nav_msgs/Odometry`), `/map` (`nav_msgs/OccupancyGrid`), `/global_costmap/costmap`, `/local_costmap/costmap`, `/robot_path` (`nav_msgs/Path`).
