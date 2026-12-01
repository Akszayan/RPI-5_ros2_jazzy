cmake_minimum_required(VERSION 3.8)
project(car_bringup)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    scripts/esp32_serial_bridge.py
    scripts/teleoperate.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
