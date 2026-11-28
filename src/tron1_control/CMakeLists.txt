cmake_minimum_required(VERSION 3.8)
project(tron1_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(pluginlib REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tron1_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(pinocchio REQUIRED)

# ONNX Runtime C++ (prebuilt, see .devcontainer/Dockerfile).
find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h HINTS $ENV{ONNXRUNTIME_ROOT}/include /opt/onnxruntime/include)
find_library(ONNXRUNTIME_LIBRARY onnxruntime HINTS $ENV{ONNXRUNTIME_ROOT}/lib /opt/onnxruntime/lib)
if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY)
  message(FATAL_ERROR "ONNX Runtime not found: set ONNXRUNTIME_ROOT")
endif()

# Core: policy, WIP model and helpers. No ROS topics, unit-tested.
add_library(tron1_control_core SHARED
  src/wheelfoot_policy.cpp
  src/wip_model.cpp
  src/wip_params.cpp
  src/resolve_path.cpp)
target_include_directories(tron1_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>
  ${ONNXRUNTIME_INCLUDE_DIR})
target_link_libraries(tron1_control_core Eigen3::Eigen yaml-cpp pinocchio::pinocchio ${ONNXRUNTIME_LIBRARY})
ament_target_dependencies(tron1_control_core rclcpp ament_index_cpp)

# Controller plugins.
add_library(tron1_controllers SHARED
  src/controllers/pd_stand.cpp
  src/controllers/rl_policy.cpp
  src/controllers/lqr_wip.cpp
  src/controllers/wbc_qp.cpp)
target_link_libraries(tron1_controllers tron1_control_core)
ament_target_dependencies(tron1_controllers rclcpp pluginlib)
pluginlib_export_plugin_description_file(tron1_control plugins.xml)

# Controller host component (+ standalone executable `controller_host_node`).
add_library(controller_host SHARED src/controller_host.cpp)
target_link_libraries(controller_host tron1_control_core)
ament_target_dependencies(controller_host rclcpp rclcpp_components pluginlib geometry_msgs sensor_msgs
  std_srvs tron1_msgs)
rclcpp_components_register_node(controller_host
  PLUGIN "tron1_control::ControllerHost"
  EXECUTABLE controller_host_node)

install(TARGETS tron1_control_core tron1_controllers controller_host
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY policies DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_wheelfoot_policy test/test_wheelfoot_policy.cpp)
  target_compile_definitions(test_wheelfoot_policy PRIVATE TRON1_CONTROL_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_wheelfoot_policy tron1_control_core)

  ament_add_gtest(test_wip_model test/test_wip_model.cpp)
  target_compile_definitions(test_wip_model PRIVATE
    WF_TRON1A_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../third_party/tron1-robot-description/pointfoot/WF_TRON1A/urdf/robot.urdf")
  target_link_libraries(test_wip_model tron1_control_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(tron1_control_core)
ament_package()
