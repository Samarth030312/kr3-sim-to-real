cmake_minimum_required(VERSION 3.8)
project(kr3_description LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch rviz meshes DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(kr3_common REQUIRED)
  find_package(yaml-cpp REQUIRED)
  ament_add_gtest(test_urdf test/test_urdf.cpp TIMEOUT 180)
  target_link_libraries(test_urdf kr3_common::kr3_common yaml-cpp ament_index_cpp::ament_index_cpp)
endif()

ament_package()
