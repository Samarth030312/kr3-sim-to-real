cmake_minimum_required(VERSION 3.8)
project(kr3_pick_place LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(kr3_interfaces REQUIRED)
find_package(kr3_metrics REQUIRED)
find_package(std_msgs REQUIRED)

add_library(${PROJECT_NAME} src/motion.cpp src/pick_place.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(${PROJECT_NAME} rclcpp rclcpp_action moveit_msgs control_msgs std_msgs
  geometry_msgs shape_msgs tf2_ros kr3_interfaces)

add_executable(pick_place src/pick_place_main.cpp)
target_link_libraries(pick_place ${PROJECT_NAME} kr3_metrics::kr3_metrics)
ament_target_dependencies(pick_place std_msgs)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS pick_place DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_report test/test_report.cpp)
  target_link_libraries(test_report ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_action moveit_msgs control_msgs std_msgs geometry_msgs shape_msgs
  tf2_ros Eigen3 kr3_interfaces)
ament_package()
