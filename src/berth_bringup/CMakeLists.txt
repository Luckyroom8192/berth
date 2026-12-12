cmake_minimum_required(VERSION 3.16)
project(berth_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps worlds
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/sensor_fault_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
