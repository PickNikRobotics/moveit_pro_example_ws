cmake_minimum_required(VERSION 3.22)
project(hangar_sim)

find_package(ament_cmake REQUIRED)
find_package(picknik_accessories REQUIRED)
find_package(fuse_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Composes fuse's estimate and MuJoCo's ground truth into the live odom -> world edge, so that
# navigation resolves odom -> base to the estimate while world -> base stays truth. Launched only
# when use_fuse is on; see robot_drivers_to_persist_sim.launch.py.
add_library(odom_world_drift_core STATIC src/odom_world_drift.cpp)
target_include_directories(odom_world_drift_core PUBLIC include)
target_compile_features(odom_world_drift_core PUBLIC cxx_std_20)
ament_target_dependencies(odom_world_drift_core fuse_msgs geometry_msgs nav_msgs rclcpp tf2 tf2_geometry_msgs tf2_ros)

add_executable(odom_world_drift src/odom_world_drift_main.cpp)
target_link_libraries(odom_world_drift odom_world_drift_core)

install(TARGETS odom_world_drift DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY
    config
    description
    launch
    maps
    objectives
    params
    waypoints
  DESTINATION
    share/${PROJECT_NAME}
)

install(PROGRAMS
  script/lidar_flattener.py
  script/odometry_joint_state_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(behaviortree_cpp_picknik REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  find_package(tf2_msgs REQUIRED)
  ament_lint_auto_find_test_dependencies()
  # odom_world_drift's free functions, truth history, and the class composed with an injected node.
  ament_add_gtest(odom_world_drift_test test/test_odom_world_drift.cpp)
  target_link_libraries(odom_world_drift_test odom_world_drift_core)
  ament_target_dependencies(odom_world_drift_test tf2_msgs)
  ament_add_gtest(queued_navigation_cleanup_test test/test_queued_navigation_cleanup.cpp)
  target_link_libraries(queued_navigation_cleanup_test behaviortree_cpp_picknik::behaviortree_cpp_picknik)
  target_compile_features(queued_navigation_cleanup_test PRIVATE cxx_std_20)
  target_compile_definitions(queued_navigation_cleanup_test PRIVATE
    HANGAR_QUEUED_OBJECTIVE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/objectives/navigate_queued_waypoints.xml")
  # Pure-data comparison of the URDF chain against the MJCF bodies; no simulator,
  # so it stays outside the long objectives suite below.
  ament_add_pytest_test(
          base_geometry_test test/test_base_geometry.py
          TIMEOUT 30
          ENV MOVEIT_CONFIG_PACKAGE=hangar_sim)
  ament_add_pytest_test(
          base_jog_config_test test/test_base_jog_config.py
          TIMEOUT 30
          ENV MOVEIT_CONFIG_PACKAGE=hangar_sim)
  ament_add_pytest_test(
          build_map_config_test test/test_build_map_config.py
          TIMEOUT 30
          ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  # launch_testing imports sibling objectives_integration_test.py at collection; it needs this ENV.
  ament_add_pytest_test(
          gripper_objectives_test test/test_gripper_objectives.py
          TIMEOUT 30
          ENV MOVEIT_CONFIG_PACKAGE=hangar_sim)
  ament_add_pytest_test(
          forward_stereo_calibration_test test/test_forward_stereo_calibration.py
          TIMEOUT 30)
  # launch_testing discovers the sibling integration module even for this source-only test.
  ament_add_pytest_test(
          planar_pose_objectives_test test/test_planar_pose_objectives.py
          TIMEOUT 30
          ENV MOVEIT_CONFIG_PACKAGE=hangar_sim)
  ament_add_pytest_test(
          lidar_flattener_test test/test_lidar_flattener.py
          TIMEOUT 60)
  # Redirect ROS node logs into the test_results tree so the test-results CI
  # artifact ships them back too. Default would be ~/.ros/log/, which lives
  # on the doomed container filesystem and never gets uploaded -- making
  # post-mortem of objective failures impossible.
  # 900 s: the suite runs ~7 min on the CI runner, and the surface-following
  # objectives carry 180 s execute budgets (EXECUTE_TIMEOUT_OVERRIDES_S in the
  # test) — two worst-case executions alone could exceed the previous 600 s.
  ament_add_pytest_test(
          objectives_integration_test test/objectives_integration_test.py
          TIMEOUT 900
          ENV MOVEIT_CONFIG_PACKAGE=hangar_sim
              MOVEIT_PRO_CAMERA_RENDERER=opengl
              MOVEIT_HOST_USER_WORKSPACE=${CMAKE_SOURCE_DIR}
              ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_results/${PROJECT_NAME}/ros_logs)
endif()

ament_package()
