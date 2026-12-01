# `pi_esp32bot` — RPi 5 + ESP32 + YDLIDAR X2 + MPU6050 SLAM Mobile Robot

Complete end-to-end ROS 2 Jazzy + ESP32 differential-drive mobile robot stack featuring **USB-Serial motor/IMU control**, **Madgwick AHRS orientation filtering**, **RF2O + EKF sensor-fused odometry (no wheel encoders)**, **Ceres pose-graph 2D SLAM (`slam_toolbox`)**, **Nav2 thin-border 2D costmaps**, and **low-latency Wi-Fi keyboard teleoperation**.

---

## Hardware Components

| Component | Role |
| :--- | :--- |
| **4WD Smart Robot Car Kit** | Chassis, 4× TT DC geared motors, and wheels (skid/differential steering) |
| **Raspberry Pi 5** | Onboard ROS 2 Jazzy compute node (LiDAR driver, ESP32 USB-serial bridge, Madgwick IMU filter, 5 GHz Wi-Fi telemetry) |
| **USB Power Bank** | Dedicated regulated 5 V power supply for the Raspberry Pi 5 & YDLIDAR X2 |
| **ESP32 DevKit** | Real-time motor PWM controller, serial watchdog, and high-rate MPU6050 acquisition (`460800` baud USB-Serial) |
| **L298N Dual H-Bridge Motor Driver** | Drives Left & Right motor pairs at 20 kHz PWM (`ENA`, `IN1`–`IN4`, `ENB`) and supplies logic power to ESP32 |
| **2× 18650 Li-ion Batteries** | Motor battery pack powering the L298N driver (~7.4 V nominal) |
| **MPU6050 (GY-521) 6-DoF IMU** | Accelerometer + Gyroscope over I2C (`400 kHz`), firmware-calibrated for $180^\circ$ roll upside-down mounting |
| **YDLIDAR X2 (360° 2D LiDAR)** | 3 kHz / 10 Hz planar laser scanner connected to RPi 5 USB (`/dev/ydlidar`) |

---

## Wiring & Pinout

### ESP32 $\leftrightarrow$ L298N Motor Driver
| Signal | ESP32 GPIO | Description |
| :--- | :---: | :--- |
| `ENA` | `GPIO 14` | Left motors 20 kHz LEDC PWM |
| `IN1` | `GPIO 27` | Left motors Direction A |
| `IN2` | `GPIO 26` | Left motors Direction B |
| `IN3` | `GPIO 25` | Right motors Direction A |
| `IN4` | `GPIO 33` | Right motors Direction B |
| `ENB` | `GPIO 32` | Right motors 20 kHz LEDC PWM |

### ESP32 $\leftrightarrow$ MPU6050 (I2C @ 400 kHz)
| Signal | ESP32 GPIO | Notes |
| :--- | :---: | :--- |
| `SDA` | `GPIO 21` | Configured at `±4 g`, `±500 °/s`, `21 Hz` DLPF |
| `SCL` | `GPIO 22` | Calibrated for $180^\circ$ X-axis roll (`Y -> -Y`, `Z -> -Z`) |

### Raspberry Pi 5 USB Serial Links
- **ESP32:** `/dev/esp32_car` @ `460800` baud (`M,<left>,<right>`, `S`, `C`, `P`; streams `50 Hz` IMU packets `I,ax,ay,az,gx,gy,gz`)
- **YDLIDAR X2:** `/dev/ydlidar` @ `115200` baud (`sample_rate: 3`, `10 Hz`, `inverted: true` CCW REP-103)

---

## Software Stack, Algorithms & Filters

| Layer | Package / File | Algorithm / Filter |
| :--- | :--- | :--- |
| **Motor & IMU Firmware** | [`esp32_firmware/ESP32_Car_Firmware.ino`](esp32_firmware/ESP32_Car_Firmware.ino) | 20 kHz PWM slew ramp (`PWM_RAMP_STEP=85` / 10 ms), 350 ms serial watchdog, 400-sample static MPU6050 bias calibration |
| **Serial Bridge** | `car_bringup/scripts/esp32_serial_bridge.py` | Non-resetting serial (`HUPCL` cleared), linear/angular normalized differential mixing (`min_pwm=120`..`255`), `25 Hz` keepalive, `BEST_EFFORT` `/cmd_vel` & `/imu/data_raw` |
| **Attitude Filter** | `imu_filter_madgwick` (`car_bringup/config/imu_filter.yaml`) | Madgwick quaternion complementary filter (`gain: 0.03`, `zeta: 0.003`, `use_mag: false`, ENU frame) $\rightarrow$ `/imu/data` |
| **Laser Odometry** | `rf2o_laser_odometry` (`CLaserOdometry2DNode.cpp`) | Planar range-flow gradient least-squares odometry with TF-ready init guard, standstill deadband, and `cov_odo` covariance propagation $\rightarrow$ `/odom_rf2o` |
| **Sensor Fusion EKF** | `robot_localization` (`ydlidar_x2_mapping/config/ekf_odom_imu.yaml`) | 15-state Extended Kalman Filter (`25 Hz`, `two_d_mode: true`) fusing RF2O `vx` + IMU `yaw` & `vyaw` $\rightarrow$ `/odometry/filtered` + `odom -> base_link` |
| **2D SLAM** | `slam_toolbox` (`ydlidar_x2_mapping/config/slam_toolbox_params.yaml`) | Ceres pose-graph optimization (`SPARSE_NORMAL_CHOLESKY`, `LEVENBERG_MARQUARDT`, `CauchyLoss`) with correlative scan matching + asynchronous loop closure $\rightarrow$ `/map` (`0.03 m/px`) |
| **Costmap & Path** | `nav2_costmap_2d`, `trajectory_path_publisher.py` | Global (`StaticLayer` + `ObstacleLayer` + `InflationLayer`, `inflation_radius: 0.05`, `cost_scaling_factor: 25.0`) + Local rolling costmap; EMA + collinearity trajectory filter |
| **Teleoperation** | `car_bringup/scripts/teleoperate.py` | Raw unbuffered `os.read` keyboard driver (`BEST_EFFORT KeepLast(1)` `/cmd_vel`) supporting Arrow keys & WASD over Wi-Fi SSH |

---

## Repository Layout

```text
pi_esp32bot/
├── README.md
├── start_rpi5_bringup.sh
├── esp32_firmware/
│   └── ESP32_Car_Firmware.ino
└── ros2_ws/
    └── src/
        ├── car_bringup/             # RPi 5 bringup, ESP32 bridge, IMU filter, teleoperate
        ├── rf2o_laser_odometry/     # Hardened RF2O laser odometry (TF wait + covariance)
        ├── ydlidar_ros2_driver/     # YDLIDAR X2 ROS 2 Jazzy driver & X2.yaml
        └── ydlidar_x2_mapping/      # EKF, slam_toolbox, Nav2 costmaps, RViz2 & saved maps
```

---

## Setup & Build

### 1. Flash ESP32 Firmware
Open [`esp32_firmware/ESP32_Car_Firmware.ino`](esp32_firmware/ESP32_Car_Firmware.ino) with **Arduino IDE** or **`arduino-cli`** (requires `Adafruit MPU6050` + `Adafruit Unified Sensor`), place the robot flat and still during boot calibration, and flash at `460800` / default upload baud.

### 2. Build on Raspberry Pi 5 (`car_bringup` & `ydlidar_ros2_driver`)
```bash
cd ~/ydlidar_ros2_ws   # or pi_esp32bot/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ydlidar_ros2_driver car_bringup
```

### 3. Build on Laptop (`ydlidar_x2_mapping`, `rf2o_laser_odometry`, `car_bringup`)
```bash
cd ~/rpi5_ws/pi_esp32bot/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rf2o_laser_odometry car_bringup ydlidar_x2_mapping
```

---

## Running SLAM & Teleop Over Wi-Fi

Keep both devices on the same network and `ROS_DOMAIN_ID` (default `0`). Wait until **Terminal 1** prints both `[ESP32] READY_SERIAL_460800` and `Lidar has started!` before starting Terminal 2.

### Terminal 1 — RPi 5 Bringup (Wi-Fi SSH)
```bash
ssh -t akszayan@10.211.10.86 "source /opt/ros/jazzy/setup.bash && source ~/ydlidar_ros2_ws/install/setup.bash && ros2 launch car_bringup robot_bringup.launch.py"
```
*(Or `./start_rpi5_bringup.sh` if using `car_bringup` in `~/ydlidar_ros2_ws` on the Pi.)*

### Terminal 2 — Laptop EKF + `slam_toolbox` + Costmap + RViz2
```bash
source /opt/ros/jazzy/setup.bash
source ~/rpi5_ws/pi_esp32bot/ros2_ws/install/setup.bash
ros2 launch ydlidar_x2_mapping slam_mapping.launch.py
```

### Terminal 3 — Keyboard Teleoperate (Laptop)
```bash
source /opt/ros/jazzy/setup.bash
source ~/rpi5_ws/pi_esp32bot/ros2_ws/install/setup.bash
ros2 run car_bringup teleoperate.py
```

**Controls:**
- `Arrow Keys` / `W A S D`: Drive (starts at MAX speed: `0.45 m/s`, `2.00 rad/s`)
- `Space`: Instant stop
- `+` / `=`: Increase speed
- `-` / `_`: Decrease speed (helpful before sharp in-room turns)
- `Q` or `Ctrl+C`: Stop motors & quit

---

## Saving & Viewing Maps

```bash
source /opt/ros/jazzy/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/rpi5_ws/pi_esp32bot/ros2_ws/src/ydlidar_x2_mapping/maps/my_map
```

Example indoor two-room + hallway SLAM map captured with this setup ([`my_map.png`](ros2_ws/src/ydlidar_x2_mapping/maps/my_map.png)):

![Saved Indoor SLAM Map](ros2_ws/src/ydlidar_x2_mapping/maps/my_map.png)
