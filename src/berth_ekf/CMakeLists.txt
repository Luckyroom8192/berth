cmake_minimum_required(VERSION 3.16)
project(berth_ekf)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(berth_ekf_core
  src/ekf_2d.cpp
)
target_compile_features(berth_ekf_core PUBLIC cxx_std_20)
target_compile_options(berth_ekf_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(berth_ekf_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(berth_ekf_core PUBLIC Eigen3::Eigen)

add_executable(ekf_node
  src/ekf_node.cpp
)
target_compile_features(ekf_node PRIVATE cxx_std_20)
target_compile_options(ekf_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(ekf_node berth_ekf_core)
ament_target_dependencies(ekf_node
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
)

install(TARGETS berth_ekf_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS ekf_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ekf_core test/test_ekf_core.cpp)
  if(TARGET test_ekf_core)
    target_link_libraries(test_ekf_core berth_ekf_core)
    target_compile_options(test_ekf_core PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endif()

ament_package()