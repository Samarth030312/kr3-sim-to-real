cmake_minimum_required(VERSION 3.8)
project(kr3_gripper_sim LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)

add_library(gripper_logic src/gripper_logic.cpp)
target_include_directories(gripper_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(gripper_logic geometry_msgs moveit_msgs shape_msgs)

add_executable(virtual_gripper src/virtual_gripper.cpp)
target_link_libraries(virtual_gripper gripper_logic)
ament_target_dependencies(virtual_gripper rclcpp rclcpp_action control_msgs moveit_msgs
  sensor_msgs std_msgs tf2 tf2_ros urdf)

add_executable(grip_force src/grip_force.cpp)
target_link_libraries(grip_force gripper_logic)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
install(TARGETS gripper_logic EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS virtual_gripper grip_force DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gripper_logic test/test_gripper_logic.cpp)
  target_link_libraries(test_gripper_logic gripper_logic)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(geometry_msgs moveit_msgs shape_msgs)
ament_package()
