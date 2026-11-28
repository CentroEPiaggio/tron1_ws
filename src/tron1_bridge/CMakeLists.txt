cmake_minimum_required(VERSION 3.8)
project(tron1_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tron1_msgs REQUIRED)
find_package(limxsdk_lowlevel REQUIRED)

# Component library; rclcpp_components also generates the standalone executable `bridge_node`.
add_library(bridge SHARED src/bridge.cpp)
target_include_directories(bridge PUBLIC include)
ament_target_dependencies(bridge rclcpp rclcpp_components sensor_msgs std_msgs std_srvs
  diagnostic_msgs tron1_msgs limxsdk_lowlevel)
rclcpp_components_register_node(bridge
  PLUGIN "tron1_bridge::Bridge"
  EXECUTABLE bridge_node)

install(TARGETS bridge
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety test/test_safety.cpp)
  target_include_directories(test_safety PRIVATE include)
  ament_target_dependencies(test_safety limxsdk_lowlevel)
endif()

ament_package()
