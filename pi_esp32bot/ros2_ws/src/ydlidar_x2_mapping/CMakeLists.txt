cmake_minimum_required(VERSION 3.8)
project(ydlidar_x2_mapping)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    scripts/sensor_time_sync.py
    scripts/trajectory_path_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
