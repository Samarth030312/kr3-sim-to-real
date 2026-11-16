cmake_minimum_required(VERSION 3.8)
project(kr3_cell LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(kr3_interfaces REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(cell_scene src/scene.cpp)
target_include_directories(cell_scene PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(cell_scene geometry_msgs moveit_msgs shape_msgs)
target_link_libraries(cell_scene yaml-cpp)

add_executable(scene_loader src/scene_loader.cpp)
target_link_libraries(scene_loader cell_scene)
ament_target_dependencies(scene_loader rclcpp moveit_msgs std_srvs)

add_executable(scene_markers src/scene_markers.cpp)
ament_target_dependencies(scene_markers rclcpp moveit_msgs shape_msgs geometry_msgs visualization_msgs kr3_interfaces)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(TARGETS cell_scene EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS scene_loader scene_markers DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scene test/test_scene.cpp)
  target_link_libraries(test_scene cell_scene)
  target_compile_definitions(test_scene PRIVATE KR3_CELL_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(geometry_msgs moveit_msgs shape_msgs yaml_cpp_vendor yaml-cpp)
ament_package()
