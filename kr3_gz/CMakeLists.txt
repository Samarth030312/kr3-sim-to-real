cmake_minimum_required(VERSION 3.8)
project(kr3_gz LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)

# Scene -> Gazebo model mapping: no Gazebo dependency, built and tested everywhere.
add_library(${PROJECT_NAME} src/scene_model.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(${PROJECT_NAME} moveit_msgs shape_msgs geometry_msgs)
install(TARGETS ${PROJECT_NAME} ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY worlds DESTINATION share/${PROJECT_NAME})  # L1 world (physics, GUI layout)

# The bridge node needs Gazebo Fortress (ignition-transport11 / ignition-msgs8): it is only
# built where L1 runs (docker target dev-gz / sim-gz). CI without Gazebo still tests the mapping.
find_package(ignition-transport11 QUIET)
find_package(ignition-msgs8 QUIET)
if(ignition-transport11_FOUND AND ignition-msgs8_FOUND)
  add_executable(gz_scene_bridge src/gz_scene_bridge.cpp)
  target_link_libraries(gz_scene_bridge ${PROJECT_NAME} ignition-transport11::core ignition-msgs8::core)
  ament_target_dependencies(gz_scene_bridge rclcpp moveit_msgs std_msgs tf2_ros tf2_eigen)
  install(TARGETS gz_scene_bridge DESTINATION lib/${PROJECT_NAME})
  message(STATUS "kr3_gz: Gazebo Fortress found, building gz_scene_bridge")
else()
  message(STATUS "kr3_gz: Gazebo Fortress not found, gz_scene_bridge skipped (L1 only)")
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scene_model test/test_scene_model.cpp)
  target_link_libraries(test_scene_model ${PROJECT_NAME})
endif()

ament_package()
