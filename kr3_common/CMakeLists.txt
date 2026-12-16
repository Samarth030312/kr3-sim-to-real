cmake_minimum_required(VERSION 3.8)
project(kr3_common LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/kuka_frames.cpp
  src/urdf_kinematics.cpp
  src/fk_validation.cpp
  src/clearance.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen tinyxml2::tinyxml2)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 tinyxml2_vendor TinyXML2)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_kuka_frames test/test_kuka_frames.cpp)
  target_link_libraries(test_kuka_frames ${PROJECT_NAME})
  ament_add_gtest(test_urdf_kinematics test/test_urdf_kinematics.cpp)
  target_link_libraries(test_urdf_kinematics ${PROJECT_NAME})
  ament_add_gtest(test_fk_validation test/test_fk_validation.cpp)
  target_link_libraries(test_fk_validation ${PROJECT_NAME})
  ament_add_gtest(test_clearance test/test_clearance.cpp)
  target_link_libraries(test_clearance ${PROJECT_NAME})
endif()

ament_package()
