cmake_minimum_required(VERSION 3.8)
project(kr3_metrics LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(SQLite3 REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/metrics.cpp src/experiment_db.cpp src/sha256.cpp src/bag_tools.cpp src/sysid.cpp src/envelope.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC SQLite::SQLite3)
# rclcpp + std_msgs public: session_link.hpp (header-only) is used by the applications
ament_target_dependencies(${PROJECT_NAME} PUBLIC rosbag2_cpp rosbag2_storage rclcpp std_msgs)

add_executable(twin_metrics src/twin_metrics.cpp)
target_link_libraries(twin_metrics ${PROJECT_NAME})
ament_target_dependencies(twin_metrics rclcpp sensor_msgs std_msgs)

add_executable(jitter_from_bag src/jitter_from_bag.cpp)

add_executable(cell_recorder src/cell_recorder.cpp)
target_link_libraries(cell_recorder ${PROJECT_NAME})
ament_target_dependencies(cell_recorder rclcpp rosbag2_cpp rosbag2_storage control_msgs sensor_msgs std_msgs)
target_link_libraries(jitter_from_bag ${PROJECT_NAME})
add_executable(sysid_from_bag src/sysid_from_bag.cpp)
target_link_libraries(sysid_from_bag ${PROJECT_NAME})
ament_target_dependencies(sysid_from_bag rclcpp control_msgs rosbag2_cpp rosbag2_storage)
add_executable(envelope_from_bag src/envelope_from_bag.cpp)
target_link_libraries(envelope_from_bag ${PROJECT_NAME})
ament_target_dependencies(envelope_from_bag rclcpp sensor_msgs rosbag2_cpp rosbag2_storage)
add_executable(tracking_from_bag src/tracking_from_bag.cpp)
target_link_libraries(tracking_from_bag ${PROJECT_NAME})
ament_target_dependencies(tracking_from_bag rclcpp control_msgs rosbag2_cpp rosbag2_storage)

# lab notebook: list / flag runs, Markdown report, CSV export
add_executable(kr3_plot src/kr3_plot.cpp)  # SVG figures from CSV tables (reports)
add_executable(kr3_lab src/kr3_lab.cpp)
target_link_libraries(kr3_lab ${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS twin_metrics jitter_from_bag tracking_from_bag sysid_from_bag envelope_from_bag cell_recorder kr3_lab kr3_plot DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rosbag2_cpp rosbag2_storage SQLite3 rclcpp std_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_envelope test/test_envelope.cpp)
  target_link_libraries(test_envelope ${PROJECT_NAME})
  ament_add_gtest(test_sysid test/test_sysid.cpp)
  target_link_libraries(test_sysid ${PROJECT_NAME})
  ament_add_gtest(test_metrics test/test_metrics.cpp)
  target_link_libraries(test_metrics ${PROJECT_NAME})
  ament_add_gtest(test_experiment_db test/test_experiment_db.cpp)
  target_link_libraries(test_experiment_db ${PROJECT_NAME})
  ament_add_gtest(test_bag_jitter test/test_bag_jitter.cpp TIMEOUT 120)
  target_link_libraries(test_bag_jitter ${PROJECT_NAME})
  ament_target_dependencies(test_bag_jitter rclcpp sensor_msgs rosbag2_cpp)
  target_compile_definitions(test_bag_jitter PRIVATE JITTER_EXE="$<TARGET_FILE:jitter_from_bag>")
endif()

ament_package()
