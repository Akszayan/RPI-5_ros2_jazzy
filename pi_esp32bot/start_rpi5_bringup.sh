#!/usr/bin/env bash
set -euo pipefail

# Start RPi 5 robot bringup (YDLIDAR X2 + ESP32 motor/IMU serial bridge + Madgwick filter)
# over Wi-Fi (10.211.10.86), mDNS (ubuntu.local), or Ethernet (192.168.50.2).

CANDIDATES=("10.211.10.86" "ubuntu.local" "192.168.50.2")
TARGET_HOST="${1:-}"

if [[ -z "${TARGET_HOST}" ]]; then
  for host in "${CANDIDATES[@]}"; do
    if ping -c 1 -W 1 "${host}" >/dev/null 2>&1; then
      TARGET_HOST="${host}"
      break
    fi
  done
fi

if [[ -z "${TARGET_HOST}" ]]; then
  echo "ERROR: Could not reach Raspberry Pi 5 at: ${CANDIDATES[*]}" >&2
  echo "Usage: $0 [pi-ip-or-hostname]" >&2
  exit 1
fi

echo "Connecting to RPi 5 at akszayan@${TARGET_HOST} ..."
exec ssh -t "akszayan@${TARGET_HOST}" "bash -lc '
  source /opt/ros/jazzy/setup.bash
  source ~/ydlidar_ros2_ws/install/setup.bash
  export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-0}
  ros2 launch car_bringup robot_bringup.launch.py
'"
