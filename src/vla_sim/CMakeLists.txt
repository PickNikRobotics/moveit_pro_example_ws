cmake_minimum_required(VERSION 3.22)
project(vla_sim)

find_package(ament_cmake REQUIRED)

# A self-contained MoveIt Pro config: MuJoCo description (scene + arm/gripper),
# MoveIt/control config, objectives, waypoints, and the agent-bridge launch.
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

install(PROGRAMS
  script/get_action_chunk_adapter.py
  script/joint_command_bridge.py
  script/select_state_joints.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  # The other docker/test_vla_*.py are not wired here: they need torch/lerobot
  # (and ONNX for the QNN export tests) and run inside the inference_server
  # container instead (see docker/README.md).
  ament_add_pytest_test(test_vla_inference_forwarder
    docker/test_vla_inference_forwarder.py
    TIMEOUT 60
  )

  ament_add_pytest_test(test_get_action_chunk_adapter
    test/test_get_action_chunk_adapter.py
    TIMEOUT 60
  )

  ament_add_pytest_test(test_runtime_launch
    test/test_runtime_launch.py
    TIMEOUT 60
  )

  ament_add_pytest_test(test_remote_inference
    test/test_remote_inference.py
    TIMEOUT 60
  )

  ament_add_pytest_test(test_joint_command_bridge
    test/test_joint_command_bridge.py
    TIMEOUT 60
  )

  ament_add_pytest_test(test_camera_optical_frames
    test/test_camera_optical_frames.py
    TIMEOUT 60
  )

  ament_add_pytest_test(test_select_state_joints
    test/test_select_state_joints.py
    TIMEOUT 60
  )

  ament_add_pytest_test(test_gripper_named_states
    test/test_gripper_named_states.py
    TIMEOUT 60
  )

  ament_add_pytest_test(test_generate_cube_stack_layouts
    test/test_generate_cube_stack_layouts.py
    TIMEOUT 60
  )

  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
