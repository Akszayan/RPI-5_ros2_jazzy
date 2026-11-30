#!/usr/bin/env bash
set -euo pipefail

# Default to Wi-Fi IP (override with RPI_HOST=akszayan@192.168.50.2 for Ethernet)
if [[ -n "${1:-}" ]]; then
  RPI_HOST="$1"
elif ping -c 1 -W 1 10.211.10.86 >/dev/null 2>&1; then
  RPI_HOST="akszayan@10.211.10.86"
else
  RPI_HOST="akszayan@192.168.50.2"
fi

echo "Starting realtime YDLIDAR X2 driver on Raspberry Pi 5 (${RPI_HOST})..."
echo "Only BestEffort KeepLast(1) /scan + static TF are streamed; RF2O/SLAM/Costmap run locally."
echo "Press Ctrl+C to stop cleanly."

ssh -tt "${RPI_HOST}" '
  source /opt/ros/jazzy/setup.bash
  source ~/ydlidar_ros2_ws/install/setup.bash
  ros2 launch ydlidar_ros2_driver ydlidar_launch.py
'
