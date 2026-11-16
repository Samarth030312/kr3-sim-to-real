cmake_minimum_required(VERSION 3.8)
project(kr3_rsi LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(urdf REQUIRED)

# C protocol library (no allocations, bounded parsing)
add_library(rsi_protocol STATIC src/rsi_protocol.c)
set_target_properties(rsi_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rsi_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(rsi_protocol m)

# C simulator of the KR C4 RSI side (L2 protocol SIL)
add_executable(kr3_rsi_sim src/kr3_rsi_sim.c)
target_link_libraries(kr3_rsi_sim rsi_protocol m)

# C++ ros2_control hardware interface
add_library(kr3_rsi_hardware SHARED src/rsi_hardware_interface.cpp)
target_include_directories(kr3_rsi_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(kr3_rsi_hardware rsi_protocol)
ament_target_dependencies(kr3_rsi_hardware hardware_interface pluginlib rclcpp rclcpp_lifecycle urdf)
pluginlib_export_plugin_description_file(hardware_interface kr3_rsi_plugin.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS rsi_protocol kr3_rsi_hardware EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS kr3_rsi_sim DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rsi_protocol test/test_rsi_protocol.cpp)
  target_link_libraries(test_rsi_protocol rsi_protocol)
  ament_add_gtest(test_rsi_sim_loop test/test_rsi_sim_loop.cpp TIMEOUT 120
    ENV KR3_RSI_SIM=$<TARGET_FILE:kr3_rsi_sim>)
  target_link_libraries(test_rsi_sim_loop rsi_protocol)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle urdf)
ament_package()
