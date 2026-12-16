cmake_minimum_required(VERSION 3.22)
project(so101_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    description
    launch
    objectives
    waypoints
  DESTINATION
    share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  # The build-closure test reads the workspace's src/ tree.
  set(SO101_SIM_TEST_ENV
      MOVEIT_CONFIG_PACKAGE=so101_sim
      USER_WS=${CMAKE_CURRENT_SOURCE_DIR}/../..)
  ament_add_pytest_test(
          so101_sim_config_test test/test_config.py
          TIMEOUT 60
          ENV ${SO101_SIM_TEST_ENV})
  ament_add_pytest_test(
          so101_sim_scene_model_test test/test_scene_model.py
          TIMEOUT 120
          ENV ${SO101_SIM_TEST_ENV})
endif()

ament_package()
