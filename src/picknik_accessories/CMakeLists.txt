cmake_minimum_required(VERSION 3.22)
project(picknik_accessories)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
find_package(fanuc_lrmate200id_support REQUIRED)

install(
  DIRECTORY
    descriptions
    macros
    mujoco_assets
  DESTINATION
    share/${PROJECT_NAME}
)

# Mujoco models in this package use relative paths to assets such as meshes and textures
# To simplify building relative paths to assets in other packages, we will copy those assets into this project's file structure

# Paths we will copy from - the assets we want to easily reference in our Mujoco model
set(FANUC_LRMATE200ID_SUPPORT_PATH "${fanuc_lrmate200id_support_DIR}/../meshes")

# Path we will copy to - the folder where the other Mujoco assets are located
set(DEST_DIR "share/${PROJECT_NAME}/mujoco_assets/")

# Copy all contents into the installed description folder
install(DIRECTORY "${FANUC_LRMATE200ID_SUPPORT_PATH}"
        DESTINATION "${DEST_DIR}"
        FILES_MATCHING PATTERN "*")

# TODO: is this lint process hanging somehow?
# if(BUILD_TESTING)
# find_package(ament_lint_auto REQUIRED)
# ament_lint_auto_find_test_dependencies()
# endif()

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")


if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(visual_odometry_config_test test/test_visual_odometry.py TIMEOUT 60)
  ament_add_pytest_test(visual_odometry_launch_test test/test_vo_launch.py TIMEOUT 60)
  ament_add_pytest_test(visual_odometry_baseline_test test/test_vo_baseline_ros.py ENV ROS_DOMAIN_ID=130 TIMEOUT 360)
  ament_add_pytest_test(visual_odometry_fusion_test test/test_vo_fusion_ros.py ENV ROS_DOMAIN_ID=161 TIMEOUT 150)
  ament_add_pytest_test(visual_odometry_control_test test/test_vo_control_ros.py ENV ROS_DOMAIN_ID=170 TIMEOUT 180)
  ament_add_pytest_test(visual_odometry_process_cleanup_test test/test_vo_process_cleanup.py TIMEOUT 30)
endif()

ament_package()
