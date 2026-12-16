cmake_minimum_required(VERSION 3.8)
project(kr3_tools LANGUAGES C CXX)
set(CMAKE_C_STANDARD 11)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(kr3_common REQUIRED)

add_executable(fk_validate src/fk_validate.cpp)
target_link_libraries(fk_validate kr3_common::kr3_common ament_index_cpp::ament_index_cpp)
add_executable(kuka_cli src/kuka_cli.cpp)
add_executable(kuka_net_check src/kuka_net_check.cpp)

# plain C: mesh sanity checks
add_executable(stl_info src/stl_info.c)
target_compile_options(stl_info PRIVATE -Wall -Wextra -Wpedantic -std=c11)

# SRDF collision matrix from the real meshes (Setup Assistant algorithm)
find_package(moveit_core REQUIRED)
find_package(moveit_setup_framework REQUIRED)
find_package(moveit_setup_srdf_plugins REQUIRED)
find_package(srdfdom REQUIRED)
find_package(urdf REQUIRED)
add_executable(compute_collision_matrix src/compute_collision_matrix.cpp)
ament_target_dependencies(compute_collision_matrix moveit_core moveit_setup_framework moveit_setup_srdf_plugins srdfdom urdf)

# Keyboard jogging through MoveIt Servo (terminal UI)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(kr3_interfaces REQUIRED)
add_executable(teleop_keyboard src/teleop_keyboard.cpp)
ament_target_dependencies(teleop_keyboard rclcpp rclcpp_action geometry_msgs control_msgs std_srvs kr3_interfaces)

find_package(sensor_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(kr3_metrics REQUIRED)
add_executable(pose_sweep src/pose_sweep.cpp)
ament_target_dependencies(pose_sweep rclcpp rclcpp_action control_msgs sensor_msgs)
find_package(rosbag2_cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
add_executable(cell_clearance src/cell_clearance.cpp)
target_link_libraries(cell_clearance kr3_common::kr3_common kr3_metrics::kr3_metrics yaml-cpp)
ament_target_dependencies(cell_clearance rclcpp rosbag2_cpp sensor_msgs std_msgs)
add_executable(fault_inject src/fault_inject.cpp)
target_link_libraries(fault_inject kr3_metrics::kr3_metrics)
ament_target_dependencies(fault_inject rclcpp rclcpp_action control_msgs controller_manager_msgs sensor_msgs kr3_interfaces)

install(TARGETS fk_validate kuka_cli kuka_net_check stl_info compute_collision_matrix teleop_keyboard fault_inject pose_sweep cell_clearance
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY examples DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tools test/test_tools.cpp TIMEOUT 120)
  target_link_libraries(test_tools ament_index_cpp::ament_index_cpp)
  target_compile_definitions(test_tools PRIVATE
    FK_EXE="$<TARGET_FILE:fk_validate>"
    CLI_EXE="$<TARGET_FILE:kuka_cli>"
    NET_EXE="$<TARGET_FILE:kuka_net_check>"
    STL_EXE="$<TARGET_FILE:stl_info>"
    CLEAR_EXE="$<TARGET_FILE:cell_clearance>")
  add_dependencies(test_tools fk_validate kuka_cli kuka_net_check stl_info cell_clearance)
endif()

ament_package()
