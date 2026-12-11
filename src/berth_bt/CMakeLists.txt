cmake_minimum_required(VERSION 3.16)
project(berth_bt)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(berth_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_library(berth_bt_nodes SHARED
  src/berth_bt_nodes.cpp
)
target_compile_features(berth_bt_nodes PUBLIC cxx_std_20)
target_compile_options(berth_bt_nodes PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(berth_bt_nodes PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(berth_bt_nodes
  behaviortree_cpp
  berth_msgs
  geometry_msgs
  nav_msgs
  rclcpp
)

install(TARGETS berth_bt_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

ament_export_libraries(berth_bt_nodes)
ament_package()