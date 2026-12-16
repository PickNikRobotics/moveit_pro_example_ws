cmake_minimum_required(VERSION 3.22)
project(hangar_sim)

find_package(ament_cmake REQUIRED)
find_package(picknik_accessories REQUIRED)
# 4.43.1 writes zero, not NaN, to the wheels on deactivate and has the velocity and acceleration limits
# config/control/picknik_ur.ros2_control.yaml sets; older releases ignore those limits without an error.
find_package(mecanum_drive_controller 4.43.1 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(wheel_odometry src/wheel_odometry.cpp)
target_compile_features(wheel_odometry PRIVATE cxx_std_20)
target_link_libraries(wheel_odometry mecanum_drive_controller::mecanum_drive_controller)
ament_target_dependencies(wheel_odometry rclcpp sensor_msgs nav_msgs std_srvs)
install(TARGETS wheel_odometry DESTINATION lib/${PROJECT_NAME})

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
  script/reset_odometry.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(behaviortree_cpp_picknik REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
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
  ament_add_pytest_test(
          sam3_costmap_test test/test_sam3_costmap.py
          TIMEOUT 120
          ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_DOMAIN_ID=213)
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
