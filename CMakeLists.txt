cmake_minimum_required(VERSION 3.8)
project(thornbots_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(dji_serial_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(sentry_localization REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(tracetools REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LidarTrack.msg" "msg/LidarTrackArray.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)
rosidl_get_typesupport_target(lidar_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
ament_export_dependencies(rosidl_default_runtime)

add_executable(room_check src/room_check.cpp)
target_compile_features(room_check PUBLIC cxx_std_17)
target_include_directories(room_check PRIVATE include)
ament_target_dependencies(room_check rclcpp dji_serial_bridge geometry_msgs nav_msgs
  sensor_msgs std_msgs diagnostic_msgs rcl_interfaces tf2_msgs tf2_ros vision_msgs)
install(TARGETS room_check DESTINATION lib/${PROJECT_NAME})

# Preloaded by chain_benchmark; nothing links it.
add_library(callback_timer MODULE src/callback_timer.cpp)
target_compile_features(callback_timer PRIVATE cxx_std_17)
ament_target_dependencies(callback_timer tracetools)
add_executable(chain_benchmark src/chain_benchmark.cpp)
target_compile_features(chain_benchmark PRIVATE cxx_std_17)
target_include_directories(chain_benchmark PRIVATE include)
ament_target_dependencies(chain_benchmark rclcpp ament_index_cpp dji_serial_bridge
  geometry_msgs rosbag2_cpp rosbag2_storage tf2_msgs)
install(TARGETS callback_timer chain_benchmark DESTINATION lib/${PROJECT_NAME})

add_library(armor_tracker STATIC src/armor_tracker.cpp)
target_compile_features(armor_tracker PUBLIC cxx_std_17)
target_include_directories(armor_tracker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(armor_tracker PUBLIC Eigen3::Eigen)

add_library(target_tracker_node STATIC src/target_tracker.cpp)
target_link_libraries(target_tracker_node PUBLIC armor_tracker)
ament_target_dependencies(target_tracker_node PUBLIC
  rclcpp dji_serial_bridge geometry_msgs std_msgs tf2 tf2_ros)
add_executable(target_tracker src/target_tracker_main.cpp)
target_link_libraries(target_tracker target_tracker_node)

foreach(core lidar_tracker_core target_manager_core target_selector_core mcb_relay_core point_to_cv_target_core aim_frames mmm_core match_wifi_guard_core)
  add_library(${core} STATIC src/${core}.cpp)
  target_compile_features(${core} PUBLIC cxx_std_17)
  target_include_directories(${core} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_link_libraries(${core} PUBLIC Eigen3::Eigen)
endforeach()

add_library(target_manager_node STATIC src/target_manager.cpp)
target_link_libraries(target_manager_node PUBLIC target_manager_core)
ament_target_dependencies(target_manager_node PUBLIC rclcpp rosgraph_msgs dji_serial_bridge std_msgs)
add_executable(target_manager src/target_manager_main.cpp)
target_link_libraries(target_manager target_manager_node)

add_library(point_to_cv_target_node STATIC src/point_to_cv_target_node.cpp)
target_link_libraries(point_to_cv_target_node PUBLIC
  point_to_cv_target_core lidar_tracker_core "${lidar_typesupport}")
ament_target_dependencies(point_to_cv_target_node PUBLIC
  rclcpp rosgraph_msgs dji_serial_bridge geometry_msgs std_msgs tf2 tf2_ros)

add_executable(target_selector src/target_selector.cpp)
target_link_libraries(target_selector target_selector_core)
ament_target_dependencies(target_selector rclcpp dji_serial_bridge geometry_msgs)

add_executable(match_wifi_guard src/match_wifi_guard.cpp)
target_link_libraries(match_wifi_guard match_wifi_guard_core)
ament_target_dependencies(match_wifi_guard rclcpp dji_serial_bridge)

add_executable(mmm src/mmm.cpp)
target_link_libraries(mmm mmm_core)
ament_target_dependencies(mmm rclcpp dji_serial_bridge nav_msgs sensor_msgs
  sentry_localization slam_toolbox tf2_ros)

add_executable(mcb_relay src/mcb_relay.cpp)
target_link_libraries(mcb_relay mcb_relay_core)
ament_target_dependencies(mcb_relay rclcpp dji_serial_bridge geometry_msgs nav_msgs)

add_executable(point_to_cv_target src/point_to_cv_target.cpp)
target_link_libraries(point_to_cv_target point_to_cv_target_node)

add_library(pose_translator_node STATIC src/pose_translator_node.cpp)
target_compile_features(pose_translator_node PUBLIC cxx_std_17)
target_include_directories(pose_translator_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(pose_translator_node PUBLIC
  rclcpp dji_serial_bridge nav_msgs sensor_msgs)

add_executable(pose_translator src/pose_translator.cpp)
target_link_libraries(pose_translator pose_translator_node)

add_library(lidar_tracker_node STATIC src/lidar_tracker_node.cpp)
target_link_libraries(lidar_tracker_node PUBLIC
  lidar_tracker_core target_selector_core "${lidar_typesupport}")
ament_target_dependencies(lidar_tracker_node PUBLIC
  rclcpp sensor_msgs nav_msgs tf2 tf2_ros dji_serial_bridge visualization_msgs)

add_executable(lidar_tracker src/lidar_tracker.cpp)
target_link_libraries(lidar_tracker lidar_tracker_node)

add_executable(lidar_self_filter src/lidar_self_filter.cpp)
ament_target_dependencies(lidar_self_filter rclcpp sensor_msgs)

add_executable(odom_tf_broadcaster src/odom_tf_broadcaster.cpp)
target_link_libraries(odom_tf_broadcaster aim_frames)
ament_target_dependencies(odom_tf_broadcaster rclcpp geometry_msgs nav_msgs tf2_ros)

install(TARGETS target_manager match_wifi_guard mmm target_tracker target_selector mcb_relay point_to_cv_target pose_translator
  lidar_self_filter lidar_tracker odom_tf_broadcaster DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/operator_workflow DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.urdf.xacro")
install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.stl")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_target_manager_core test/test_target_manager_core.cpp)
  target_link_libraries(test_target_manager_core target_manager_core)
  ament_add_gtest(test_target_manager_node test/test_target_manager_node.cpp)
  target_link_libraries(test_target_manager_node target_manager_node)
  ament_add_gtest(test_target_tracker_node test/test_target_tracker_node.cpp)
  target_link_libraries(test_target_tracker_node target_tracker_node target_manager_node)
  ament_target_dependencies(test_target_tracker_node rosgraph_msgs)
  ament_add_gtest(test_room_check_core test/test_room_check_core.cpp)
  target_compile_features(test_room_check_core PUBLIC cxx_std_17)
  target_include_directories(test_room_check_core PRIVATE include)
  ament_add_gtest(test_match_wifi_guard_core test/test_match_wifi_guard_core.cpp)
  target_link_libraries(test_match_wifi_guard_core match_wifi_guard_core)
  ament_add_gtest(test_mmm_core test/test_mmm_core.cpp)
  target_link_libraries(test_mmm_core mmm_core)
  option(THORNBOTS_MMM_SIM_TEST "Run MMM full-stack sim test (requires built sim overlay)" OFF)
  if(THORNBOTS_MMM_SIM_TEST)
    find_package(launch_testing_ament_cmake REQUIRED)
    add_launch_test(integration/test_mmm_launch.py TIMEOUT 180)
  endif()
  ament_add_gtest(test_armor_tracker test/test_armor_tracker.cpp)
  target_link_libraries(test_armor_tracker armor_tracker)
  ament_add_gtest(test_target_selector_core test/test_target_selector_core.cpp)
  target_link_libraries(test_target_selector_core target_selector_core)
  ament_add_gtest(test_mcb_relay_core test/test_mcb_relay_core.cpp)
  target_link_libraries(test_mcb_relay_core mcb_relay_core)
  ament_add_gtest(test_point_to_cv_target_core test/test_point_to_cv_target_core.cpp)
  target_link_libraries(test_point_to_cv_target_core point_to_cv_target_core)
  ament_add_gtest(test_point_to_cv_target_node test/test_point_to_cv_target_node.cpp)
  target_link_libraries(test_point_to_cv_target_node point_to_cv_target_node)
  ament_add_gtest(test_pose_translator_node test/test_pose_translator_node.cpp)
  target_link_libraries(test_pose_translator_node pose_translator_node)
  ament_add_gtest(test_lidar_tracker_core test/test_lidar_tracker_core.cpp)
  target_link_libraries(test_lidar_tracker_core lidar_tracker_core)
  ament_add_gtest(test_lidar_tracker_node test/test_lidar_tracker_node.cpp)
  target_link_libraries(test_lidar_tracker_node lidar_tracker_node)
  ament_add_gtest(test_aim_frames test/test_aim_frames.cpp)
  target_link_libraries(test_aim_frames aim_frames)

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
  find_package(rclcpp_components REQUIRED)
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
