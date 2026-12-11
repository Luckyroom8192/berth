cmake_minimum_required(VERSION 3.16)
project(berth_mpc)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(osqp_vendor REQUIRED)
find_package(osqp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(berth_mpc_core
  src/kinematic_mpc.cpp
)
set_target_properties(berth_mpc_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(berth_mpc_core PUBLIC cxx_std_20)
target_compile_options(berth_mpc_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(berth_mpc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(berth_mpc_core
  PUBLIC Eigen3::Eigen
  PRIVATE osqp::osqp
)

add_library(berth_mpc_controller SHARED
  src/mpc_controller.cpp
)
target_compile_features(berth_mpc_controller PUBLIC cxx_std_20)
target_compile_options(berth_mpc_controller PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(berth_mpc_controller berth_mpc_core)
ament_target_dependencies(berth_mpc_controller
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

pluginlib_export_plugin_description_file(nav2_core plugins.xml)

install(TARGETS berth_mpc_core berth_mpc_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mpc_core test/test_mpc_core.cpp)
  if(TARGET test_mpc_core)
    target_link_libraries(test_mpc_core berth_mpc_core)
    target_compile_options(test_mpc_core PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endif()

ament_package()