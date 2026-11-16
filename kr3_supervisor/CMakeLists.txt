cmake_minimum_required(VERSION 3.8)
project(kr3_supervisor LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(kr3_interfaces REQUIRED)

add_library(supervisor_core src/supervisor_core.cpp)
target_include_directories(supervisor_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)

add_executable(cell_supervisor src/supervisor_node.cpp)
target_link_libraries(cell_supervisor supervisor_core)
ament_target_dependencies(cell_supervisor rclcpp sensor_msgs controller_manager_msgs lifecycle_msgs kr3_interfaces)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS supervisor_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS cell_supervisor DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_supervisor_core test/test_supervisor_core.cpp)
  target_link_libraries(test_supervisor_core supervisor_core)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_package()
