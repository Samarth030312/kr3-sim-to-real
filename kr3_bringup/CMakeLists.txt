cmake_minimum_required(VERSION 3.8)
project(kr3_bringup LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_action REQUIRED)
  find_package(control_msgs REQUIRED)
  find_package(controller_manager_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(Eigen3 REQUIRED)
  find_package(kr3_interfaces REQUIRED)
  find_package(kr3_pick_place REQUIRED)
  find_package(kr3_metrics REQUIRED)

  # C++ end-to-end tests: each starts `ros2 launch kr3_bringup cell.launch.xml` itself,
  # in its own DDS domain. Launch logs go to the test results directory.
  set(_log_dir ${CMAKE_BINARY_DIR}/test_results/${PROJECT_NAME})
  macro(kr3_stack_test name timeout domain)
    kr3_stack_test_src(${name} test/${name}.cpp ${timeout} ${domain})
  endmacro()
  # one test source built for another level (a compile definition selects the level)
  macro(kr3_stack_test_src name src timeout domain)
    ament_add_gtest(${name} ${src} TIMEOUT ${timeout}
      ENV ROS_DOMAIN_ID=${domain} KR3_TEST_LOG_DIR=${_log_dir} KR3_LOG_DIR=${_log_dir}
          IGN_PARTITION=kr3_test_${domain} GZ_PARTITION=kr3_test_${domain})
    target_include_directories(${name} PRIVATE test)
    target_include_directories(${name} SYSTEM PRIVATE ${EIGEN3_INCLUDE_DIRS})
    ament_target_dependencies(${name} rclcpp rclcpp_action control_msgs controller_manager_msgs
      geometry_msgs sensor_msgs std_srvs tf2_ros kr3_interfaces)
  endmacro()

  # config consistency (no stack): per-mode controller files and the L1 servo model
  find_package(yaml_cpp_vendor REQUIRED)
  find_package(yaml-cpp REQUIRED)
  ament_add_gtest(test_controller_config_sync test/test_controller_config_sync.cpp)
  target_link_libraries(test_controller_config_sync yaml-cpp)
  target_compile_definitions(test_controller_config_sync PRIVATE KR3_BRINGUP_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

  kr3_stack_test(test_launch_policy 240 60)
  kr3_stack_test(test_l0_supervisor_gate 300 61)
  # same gate and watchdog tests against Gazebo physics (L1), when Fortress is installed
  find_package(ign_ros2_control QUIET)
  if(ign_ros2_control_FOUND)
    ament_add_gtest(test_l1_supervisor_gate test/test_l0_supervisor_gate.cpp TIMEOUT 420
      ENV ROS_DOMAIN_ID=66 KR3_TEST_LOG_DIR=${_log_dir} KR3_LOG_DIR=${_log_dir}
          IGN_PARTITION=kr3_test_66 GZ_PARTITION=kr3_test_66)
    target_compile_definitions(test_l1_supervisor_gate PRIVATE KR3_GATE_L1)
    target_include_directories(test_l1_supervisor_gate PRIVATE test)
    target_include_directories(test_l1_supervisor_gate SYSTEM PRIVATE ${EIGEN3_INCLUDE_DIRS})
    ament_target_dependencies(test_l1_supervisor_gate rclcpp rclcpp_action control_msgs
      controller_manager_msgs geometry_msgs sensor_msgs std_srvs tf2_ros kr3_interfaces)
    # Servo teleop on Gazebo physics (L1)
    kr3_stack_test_src(test_l1_teleop_servo test/test_l0_teleop_servo.cpp 420 68)
    target_compile_definitions(test_l1_teleop_servo PRIVATE KR3_TELEOP_MODE="gz")
  endif()
  kr3_stack_test(test_l0_moveit_pick_place 2400 62)
  target_link_libraries(test_l0_moveit_pick_place kr3_pick_place::kr3_pick_place)
  kr3_stack_test(test_l0_teleop_servo 300 63)
  # Servo teleop over the RSI protocol simulator (L2)
  kr3_stack_test_src(test_l2_teleop_servo test/test_l0_teleop_servo.cpp 300 67)
  target_compile_definitions(test_l2_teleop_servo PRIVATE KR3_TELEOP_MODE="rsisim")
  # L2 protocol SIL: our RSI interface against the C KR C4 simulator over UDP
  kr3_stack_test(test_l2_rsisim 300 64)
  kr3_stack_test(test_l0_recording 300 65)
  target_link_libraries(test_l0_recording kr3_metrics::kr3_metrics)
endif()

ament_package()
