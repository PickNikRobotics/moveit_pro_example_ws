cmake_minimum_required(VERSION 3.22)
project(moveit_pro_sam2)

# Force symlink installation instead of copying files
set(CMAKE_INSTALL_MODE ABS_SYMLINK)

find_package(ament_cmake REQUIRED)

# A clone without the LFS objects, for example one that set lfs.fetchexclude,
# holds Git LFS pointer files, which build fine but fail to load at run time.
# Each model is a configure dependency, so the check reruns when it changes.
file(GLOB SAM2_MODEL_FILES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/models/*.onnx")
foreach(model_file IN LISTS SAM2_MODEL_FILES)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${model_file}")
  file(READ "${model_file}" model_header LIMIT 32)
  if(model_header MATCHES "^version https://git-lfs")
    message(WARNING "${model_file} is a Git LFS pointer, so the SAM2 Objectives "
      "cannot load it. Run `git config --unset lfs.fetchexclude; git lfs pull` "
      "in the workspace, then rebuild moveit_pro_sam2.")
  endif()
endforeach()

install(
  DIRECTORY
    models
  DESTINATION
    share/${PROJECT_NAME}
)

# License notices must remain available if the install tree is redistributed
# independently of the source workspace. Use an explicit copy because this
# package otherwise installs large model files as absolute symlinks.
install(
  CODE "
    file(MAKE_DIRECTORY \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}\")
    execute_process(
      COMMAND \"${CMAKE_COMMAND}\" -E copy_if_different
        \"${CMAKE_CURRENT_SOURCE_DIR}/LICENSE\"
        \"${CMAKE_CURRENT_SOURCE_DIR}/LICENSE.build\"
        \"${CMAKE_CURRENT_SOURCE_DIR}/NOTICE\"
        \"${CMAKE_CURRENT_SOURCE_DIR}/README.md\"
        \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}\"
      COMMAND_ERROR_IS_FATAL ANY
    )
  "
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # ament_copyright cannot classify the dual Apache-2.0 + BSD-3-Clause
  # contribution statement in CONTRIBUTING.md.
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
