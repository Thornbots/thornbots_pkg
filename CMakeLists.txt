cmake_minimum_required(VERSION 3.14)
project(thornbots_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(dji_serial_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tracetools REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LidarTrack.msg" "msg/LidarTrackArray.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)

thornbots_rust_nodes(OWN_INTERFACES NODES
  chain_benchmark lidar_self_filter lidar_tracker match_wifi_guard mcb_relay mmm odom_tf_broadcaster
  operator_workflow point_to_cv_target pose_translator room_check target_manager target_selector
  target_tracker)

# Preloaded by chain_benchmark; nothing links it.
add_library(callback_timer MODULE src/callback_timer.cpp)
target_compile_features(callback_timer PRIVATE cxx_std_17)
ament_target_dependencies(callback_timer tracetools)
install(TARGETS callback_timer DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.urdf.xacro")
install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.stl")

if(BUILD_TESTING)
  option(THORNBOTS_MMM_SIM_TEST "Run MMM full-stack sim test (requires built sim overlay)" OFF)
  if(THORNBOTS_MMM_SIM_TEST)
    find_package(launch_testing_ament_cmake REQUIRED)
    add_launch_test(integration/test_mmm_launch.py TIMEOUT 180)
  endif()

  find_package(ament_cmake_pytest REQUIRED)
  # --deselect: launch_testing 3.4.12 makes pytest disregard --ignore.
  ament_add_pytest_test(thornbots_pkg_pytest test TIMEOUT 300
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio --deselect=test/test_chain_benchmark_ros.py --deselect=test/test_full_stack_ros.py")
  # Own ctest: with every retry used it makes 12 chain runs, each bounded near 38 s.
  ament_add_pytest_test(thornbots_pkg_chain_benchmark test/test_chain_benchmark_ros.py TIMEOUT 480
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  set_tests_properties(thornbots_pkg_chain_benchmark PROPERTIES RUN_SERIAL TRUE)

  # Skips unless FULL_STACK_ENGINE is set: it needs an Orin and the Isaac ROS packages.
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_components REQUIRED)
  find_package(sensor_msgs REQUIRED)
  add_library(full_stack_camera SHARED test/full_stack/camera.cpp)
  target_compile_features(full_stack_camera PRIVATE cxx_std_17)
  ament_target_dependencies(full_stack_camera rclcpp rclcpp_components sensor_msgs
    dji_serial_bridge)
  rclcpp_components_register_nodes(full_stack_camera "thornbots_pkg::FullStackCamera")
  install(TARGETS full_stack_camera DESTINATION lib)
  ament_add_pytest_test(thornbots_pkg_full_stack test/test_full_stack_ros.py TIMEOUT 480
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "PYTEST_ADDOPTS=-p no:anyio")
  set_tests_properties(thornbots_pkg_full_stack PROPERTIES RUN_SERIAL TRUE)
endif()

ament_package()
