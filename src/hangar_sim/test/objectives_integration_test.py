# Copyright 2025 PickNik Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the PickNik Inc. nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Integration tests for the hangar_sim objective library."""

import copy
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import rclpy
import tf2_ros
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
import yaml
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from control_msgs.action import GripperCommand
from controller_manager_msgs.srv import ListControllers
from moveit_core_msgs.msg import (
    CollisionObject,
    MoveItErrorCodes,
    PlanningSceneComponents,
)
from moveit_core_msgs.srv import GetPlanningScene
from moveit_studio_sdk_msgs.action import DoObjectiveSequence
from moveit_pro_test_utils.objective_test_fixture import (
    DEFAULT_OBJECTIVE_WAIT_S,
    EndStateSpec,
    ExecuteObjectiveResource,
    JointTarget,
    MUJOCO_RESET_SERVICE,
    execute_objective_resource as execute_objective_resource,
    get_objective_pytest_params,
    run_objective,
    wait_for_action_servers,
    wait_for_services,
)


@pytest.fixture(autouse=True)
def reset_simulation_before_test(
    execute_objective_resource: ExecuteObjectiveResource,
) -> None:
    """Reset through the config's Objective so AMCL is reseeded after the odometry jump."""
    run_objective(
        "Reset MuJoCo Sim",
        False,
        execute_objective_resource,
        objective_wait_time=120.0,
    )


# Loop-style objectives cancelled mid-execution rather than waited to
# completion. "Plan Path Along Surface - Loop" wraps the surface-following
# sequence in RepeatUnlessFailureEachTick, so it never terminates on its own.
#
# NOTE (jazzy watch-item): this objective ticks SendPointCloudToUI. If the
# first dispatched CI run reproduces the jazzy `pcl::fromPCLPointCloud2: No
# data to copy` crash, move this entry to skip_objectives and cite the
# PR #19531 subscriber-gated render-skip follow-up.
cancel_objectives = {
    "Plan Path Along Surface - Loop",
}

# Objectives skipped entirely, each with the reason it is not run in CI. The
# non-runnable objectives (runnable="false" in their MetadataFields) are
# filtered out by the fixture and need not be listed here.
skip_objectives = {
    # ML segmentation / grasp pipelines: ONNX inference runs on CPU in CI
    # (the GPU runner backs MuJoCo's EGL render only), so these time out --
    # same class lab_sim skips for the same reason.
    "ML Move Boxes to Loading Zone",
    "Move Boxes Looping",  # RepeatUnlessFailureEachTick loop over the ML pick pipeline above.
    # SAM3 diagnostic: needs the moveit_pro_sam3 model package, which the CI
    # image does not ship (GetMasks2DFromExemplar fails to resolve the encoder
    # model path). Same ML-inference class as the skips above.
    "Calibrate SAM3 Mask Areas",
    "Mark SAM3 Navigation Obstacles",  # Requires the SAM3 bundle absent from CI.
    "SAM3 Navigation Demo",  # Requires the SAM3 bundle and operator goal/path approval.
    "Set Up SAM3 Navigation Demo",  # Operator-controlled demo fixture, verified manually.
    "Remove SAM3 Demo Obstacle",  # Operator-controlled demo fixture, verified manually.
    "Segment Image from Point",
    "Segment Image from Text Prompt",
    "Segment Point Cloud from Clicked Point",
    # User input required: no primary UI is attached in headless CI, so these
    # block on a pose-from-user prompt or an MTC-solution/path approval that
    # never arrives.
    "Navigate to Clicked Point",  # GetPlanarPoseFromUser + WaitForUserPathApproval.
    "Navigate to Clicked Point with Replanning",  # GetPlanarPoseFromUser.
    "Navigate Queued Waypoints",  # Confirmed planar collection + per-leg path approval require an operator.
    "Localize Robot",  # GetPlanarPoseFromUser requires the operator to confirm the pose.
    "Build Map",  # Requires operator Start, teleoperation, and Save Map/Discard input.
    # AMCL can lose track during the earlier "Plan Path Along Surface - Loop", and the scan check then rejects.
    "Refine Localization In Place",
    # IsUserAvailable returns FAILURE headless, so its top-level Sequence
    # fails before reaching WaitForMTCSolutionApproval.
    "Cartesian Plan Simple Square",
    # Core-library objectives (moveit_pro_objectives) aggregated into every
    # config. These require operator input or approval unavailable in this sweep.
    "Teleoperate",  # DoTeleoperateAction rejects the goal with no UI subscribed.
    "Marker Visualization Example",  # GetTextFromUser server unavailable headless.
    "Collect Planar Waypoints",  # GetPlanarPoseFromUser requires confirmed selections.
    # A 121 m drive for scoring odometry against ground truth, not a smoke test;
    # it is run by hand.
    "Navigate Hangar Loop",
}

# Execute-timeout overrides for objectives that legitimately exceed the 90 s
# default on the CI runner. The surface-following objectives run the full
# wrist-snap -> raster-generation -> Cartesian-plan pipeline; on the shared CI
# runner the single-pass variant needs >90 s and the 3-pass variant passed with
# only ~20 s of headroom. (Before the nav2 TF fix these objectives failed fast
# at the point-cloud transform ~30 s in, so the default budget never bound.)
EXECUTE_TIMEOUT_OVERRIDES_S = {
    "Plan Path Along Surface": 180.0,
    "Plan Path Along Surface 3 Passes": 180.0,
}

# Action servers the hangar_sim tree types need before any objective runs.
# hangar_sim drives a vacuum gripper through ros2_control's
# GripperActionController (config/control/picknik_ur.ros2_control.yaml), which
# advertises this GripperCommand action once control comes up.
required_action_servers: list[tuple[type, str]] = [
    (GripperCommand, "/vacuum_gripper/gripper_cmd"),
]


@pytest.fixture(scope="module", autouse=True)
def wait_for_mujoco_reset_service(
    execute_objective_resource: ExecuteObjectiveResource,
) -> None:
    """Wait for MuJoCo's reset service before per-test reset Objectives run; it can advertise after the agent heartbeat."""
    wait_for_services(
        execute_objective_resource.node, [MUJOCO_RESET_SERVICE], timeout_sec=120.0
    )


# Controllers the config spawns at startup (config.yaml ros2_control
# controllers_active_at_startup + controllers_inactive_at_startup), read from
# the config itself so the list cannot drift from it. The spawners run with
# --controller-manager-timeout 180 and can lag several minutes behind the
# first tests on a loaded CI runner, so the first controller-using objective
# (cartesian_draw_geometry_from_file) raced them and failed SwitchController
# with "Controller joint_trajectory_controller is not an existing controller"
# or "command interface ... is not available".
_CONFIG_YAML_PATH = Path(__file__).parent.parent / "config" / "config.yaml"


def _spawned_controllers_from_config() -> frozenset[str]:
    """Read the spawned-controller names from hangar_sim's config.yaml."""
    with _CONFIG_YAML_PATH.open("r", encoding="utf-8") as config_file:
        ros2_control = yaml.safe_load(config_file)["ros2_control"]
    return frozenset(
        ros2_control["controllers_active_at_startup"]
        + ros2_control["controllers_inactive_at_startup"]
    )


REQUIRED_CONTROLLERS = _spawned_controllers_from_config()
# A controller in either of these states is loaded and configured.
CONFIGURED_CONTROLLER_STATES = ("inactive", "active")
CONTROLLER_LOAD_TIMEOUT_S = 300.0
LIST_CONTROLLERS_CALL_TIMEOUT_S = 10.0


@pytest.fixture(scope="module", autouse=True)
def wait_for_controllers_loaded(
    execute_objective_resource: ExecuteObjectiveResource,
) -> None:
    """Block until every spawned controller is loaded and configured.

    Waits for each controller in ``REQUIRED_CONTROLLERS`` to report
    ``inactive`` or ``active`` from ``/controller_manager/list_controllers``,
    once per module. ``inactive`` is enough: SwitchController activates a
    configured controller on demand.

    Defined after ``wait_for_mujoco_reset_service`` on purpose: pytest runs
    module-scoped autouse fixtures in definition order, and the MuJoCo reset
    service must be warm before the first per-test reset regardless of how
    long the controller wait takes. Keep this fixture below that one.
    """
    node = execute_objective_resource.node
    client = node.create_client(ListControllers, "/controller_manager/list_controllers")
    missing = set(REQUIRED_CONTROLLERS)
    deadline = time.monotonic() + CONTROLLER_LOAD_TIMEOUT_S
    try:
        while time.monotonic() < deadline:
            if not client.wait_for_service(timeout_sec=1.0):
                continue
            future = client.call_async(ListControllers.Request())
            call_deadline = time.monotonic() + LIST_CONTROLLERS_CALL_TIMEOUT_S
            while not future.done() and time.monotonic() < call_deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not future.done():
                # Abandoning an in-flight future and destroying the client
                # later trips rcl "use after free" errors — cancel it first.
                future.cancel()
                # Pace the retry instead of re-issuing the call back-to-back.
                rclpy.spin_once(node, timeout_sec=0.5)
                continue
            response = future.result()
            configured = {
                controller.name
                for controller in response.controller
                if controller.state in CONFIGURED_CONTROLLER_STATES
            }
            missing = set(REQUIRED_CONTROLLERS) - configured
            if not missing:
                return
            rclpy.spin_once(node, timeout_sec=0.5)
        pytest.fail(
            f"Controllers not loaded and configured within "
            f"{CONTROLLER_LOAD_TIMEOUT_S:.1f}s: {sorted(missing)}. "
            "Objectives that switch controllers cannot run."
        )
    finally:
        node.destroy_client(client)


# Fixed and end-effector frames the Cartesian objectives visualize and plan
# against (VisualizePose / PlanCartesianPath look up TF_FIXED_FRAME ->
# TF_TIP_FRAME).
TF_FIXED_FRAME = "world"
TF_TIP_FRAME = "grasp_link"
TF_WARMUP_TIMEOUT_S = 120.0


@pytest.fixture(scope="module", autouse=True)
def wait_for_robot_tf(
    execute_objective_resource: ExecuteObjectiveResource,
) -> None:
    """Block until ``world -> grasp_link`` is on ``/tf``, once per module.

    ``grasp_link``'s transform only appears after robot_state_publisher and the
    arm controllers start streaming joint states, which lags the agent
    heartbeat on a cold backend. The Cartesian objectives look it up
    immediately, so on the slower jazzy runner the first one
    (``cartesian_draw_geometry_from_file``) raced TF and failed with "Cannot
    find transform between frames ``world`` and ``grasp_link``". Spinning a
    short-lived listener until the transform resolves removes that startup race
    without masking the objective.
    """
    node = execute_objective_resource.node
    buffer = tf2_ros.Buffer()
    # spin_thread=False: we pump the node manually below, matching the rest of
    # the fixture's single-threaded spin model (no background TF thread).
    tf2_ros.TransformListener(buffer, node, spin_thread=False)
    deadline = time.monotonic() + TF_WARMUP_TIMEOUT_S
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if buffer.can_transform(TF_FIXED_FRAME, TF_TIP_FRAME, Time()):
            return
    pytest.fail(
        f"{TF_FIXED_FRAME} -> {TF_TIP_FRAME} transform not available within "
        f"{TF_WARMUP_TIMEOUT_S:.1f}s; cannot run Cartesian objectives."
    )


# --- End-state correctness checks ---
#
# A small, deterministic set of objectives gets an end-state assertion beyond
# SUCCESS/FAILURE. Broad population is out of scope (follow-up tied to #17769).
#
# "Move to Arm Upright" drives arm_only to the saved "Arm upright" waypoint through joint_trajectory_controller. Resolve the expected arm joints from /get_saved_waypoints, the same source the Objective uses.
JOINT_CHECK_OBJECTIVE = "Move to Arm Upright"
JOINT_CHECK_WAYPOINT = "Arm upright"
MANIPULATOR_ARM_JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


def _expected_end_state_by_id(
    objective_id: str,
    resource: ExecuteObjectiveResource,
) -> dict[str, EndStateSpec] | None:
    """Build the end-state spec for objectives we assert on; None otherwise.

    Resolves the waypoint target lazily, only for the objective under test, so
    a missing /get_saved_waypoints surfaces solely on the objective that needs
    it rather than penalizing the whole suite.
    """
    if objective_id != JOINT_CHECK_OBJECTIVE:
        return None
    waypoint_joints = resource.get_waypoint_target(
        JOINT_CHECK_WAYPOINT, joint_group_name="arm_only"
    )
    arm_target = {joint: waypoint_joints[joint] for joint in MANIPULATOR_ARM_JOINTS}
    return {objective_id: EndStateSpec(joints=JointTarget(positions=arm_target))}


BASE_LINK_FRAME = "ridgeback_base_link"
# Phase 1: how long to wait for the FIRST transform into the base link (and the
# first /odom message) before declaring the stack broken. Generous on purpose:
# it only bounds startup latency on a loaded CI runner, not the assertion.
TF_FIRST_SIGHTING_TIMEOUT_S = 60.0
# Phase 2: once the frame has been seen, how long to keep sampling to catch
# additional (conflicting) parents. Competing publishers broadcast at 10-120 Hz,
# so a second parent would appear hundreds of times within this window.
TF_PARENT_SAMPLE_DURATION_S = 4.0


def _mjcf_base_ride_height() -> float:
    """z of the MJCF base body, which moves only in x, y and yaw."""
    mjcf = Path(__file__).parent.parent / "description" / "ur5e_ridgeback.xml"
    anchor = (
        ET.parse(mjcf).getroot().find("worldbody/body[@name='base_platform_rotation']")
    )
    assert anchor is not None, f"{mjcf.name} has no base_platform_rotation body"
    return float(anchor.get("pos", "0 0 0").split()[2])


def test_base_link_has_single_tf_parent(
    execute_objective_resource: ExecuteObjectiveResource,
) -> None:
    """The live transform into ridgeback_base_link must have exactly one publisher.

    Regression guard for the three-parent TF conflict (MuJoCo lidar fill-in
    chain, MuJoCo odom TF, and robot_state_publisher all claiming the frame),
    which made the robot oscillate below base_link in the web UI.
    The EKF's state_estimator owns the edge, since the URDF is rooted at
    ridgeback_base_link; a second parent appearing here means a MuJoCo TF
    publisher was re-enabled (check odom_publish_tf and base_link_name in the
    ros2_control xacro).
    """
    node = execute_objective_resource.node
    parents: set[str] = set()
    odom_z_samples: list[float] = []

    def collect(msg: TFMessage) -> None:
        for transform in msg.transforms:
            if transform.child_frame_id == BASE_LINK_FRAME:
                parents.add(transform.header.frame_id)

    def collect_odom(msg: Odometry) -> None:
        odom_z_samples.append(msg.pose.pose.position.z)

    subscription = node.create_subscription(TFMessage, "/tf", collect, 100)
    # The odom edge is the URDF root's only placement, so /odom must carry the
    # base's ride height rather than odom_planar's zeroed z.
    odom_subscription = node.create_subscription(
        Odometry, "/odom", collect_odom, qos_profile_sensor_data
    )
    # Phase 1: wait for the first sighting so slow stack bring-up on a loaded
    # CI runner cannot masquerade as "wrong publishers" (or eat into the
    # sampling window below).
    first_sighting_deadline = time.monotonic() + TF_FIRST_SIGHTING_TIMEOUT_S
    while time.monotonic() < first_sighting_deadline and not (
        parents and odom_z_samples
    ):
        rclpy.spin_once(node, timeout_sec=0.1)

    # Distinguish "frame never seen" (a startup failure or renamed frame) from
    # "wrong publishers" so failures read correctly.
    assert parents, (
        f"No transform into {BASE_LINK_FRAME} observed on /tf within "
        f"{TF_FIRST_SIGHTING_TIMEOUT_S:.1f}s — robot_state_publisher may not "
        f"be up, or the frame was renamed."
    )

    # Phase 2: the frame is live; sample long enough that any competing
    # publisher (10-120 Hz) would land in `parents`.
    sample_deadline = time.monotonic() + TF_PARENT_SAMPLE_DURATION_S
    while time.monotonic() < sample_deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(subscription)
    node.destroy_subscription(odom_subscription)
    assert parents == {"odom"}, (
        f"Expected the EKF's odom as the sole TF parent of {BASE_LINK_FRAME}, "
        f"saw parents: {sorted(parents)}"
    )
    assert (
        odom_z_samples
    ), "No /odom messages observed; the wheel_odometry node may be off."
    ride_height = _mjcf_base_ride_height()
    assert all(abs(z - ride_height) < 1e-6 for z in odom_z_samples), (
        f"/odom pose z should stay at the MJCF base's {ride_height:.6f} m ride "
        f"height; saw {min(odom_z_samples):.6f}..{max(odom_z_samples):.6f} m. "
        f"Check odom_planar in the ros2_control xacro."
    )


# --- Placed-box obstacles ---
#
# Register released boxes after retreat or retreat failure. Exercise the real placement bookkeeping against the live planning scene, replacing motion and release with checked stand-ins.
OBJECTIVES_DIR = Path(__file__).parent.parent / "objectives"
SUCCEED = '<Action ID="AlwaysSuccess" />'
FAIL = '<Action ID="AlwaysFailure" />'
# Hover, release and lift must not see the current box's obstacle yet.
NO_CURRENT_BOX = (
    '<Control ID="Sequence">'
    '<Action ID="GetCurrentPlanningScene" planning_scene_msg="{scene}" />'
    '<Decorator ID="Inverter">'
    '<Action ID="IsCollisionObjectInPlanningScene" planning_scene="{scene}"'
    ' collision_object_name="{placed_box_id}" />'
    "</Decorator>"
    "</Control>"
)
PLACED_BOXES = ("placed_box_0", "placed_box_1")
HOVER_MARKER = "drop_hover_checked"
RELEASE_MARKER = "drop_release_checked"
LIFT_MARKER = "drop_lift_checked"
TEST_OBJECTS = PLACED_BOXES + (HOVER_MARKER, RELEASE_MARKER, LIFT_MARKER)
# box.stl is a 0.25 m cube; one resting on the hangar floor is centered here.
RESTING_BOX_CENTER_Z = 0.125
OBJECTIVE_XML_TIMEOUT_S = 60.0


def _checked_stand_in(marker: str, outcome: str) -> str:
    """Leave a marker only after checking that the current box is not registered yet."""
    sequence = ET.fromstring(NO_CURRENT_BOX)
    sequence.append(
        ET.Element(
            "Action",
            ID="AddCollisionMesh",
            object_id=marker,
            pose="{placed_box_pose}",
            mesh_file_path="package://hangar_sim/objectives/box.stl",
            scale="1;1;1",
            overwrite="true",
        )
    )
    sequence.append(ET.fromstring(outcome))
    return ET.tostring(sequence, encoding="unicode")


def _objective_xml(*steps: ET.Element) -> str:
    root = ET.Element("root", BTCPP_format="4", main_tree_to_execute="Box Placement")
    tree = ET.SubElement(root, "BehaviorTree", ID="Box Placement")
    ET.SubElement(tree, "Control", ID="Sequence").extend(steps)
    return ET.tostring(root, encoding="unicode")


def _place_two_boxes_xml(hover: str, release: str, lift: str) -> str:
    """Exercise placement bookkeeping for two boxes, replacing only motion and release."""
    place_pose = ET.parse(OBJECTIVES_DIR / "ml_move_boxes_to_loading_zone.xml").find(
        ".//Action[@ID='CreatePoseStamped'][@pose_stamped='{place_pose}']"
    )
    pick_and_place = ET.parse(
        OBJECTIVES_DIR / "move_boxes_to_loading_zone_from_waypoint.xml"
    )
    pick_lift = pick_and_place.find(".//Action[@ID='ExecuteTrajectory']")
    steps = list(pick_and_place.find(".//Action[@ID='ExecuteTrajectory']/.."))
    after_lift = steps[steps.index(pick_lift) + 1 :]

    def placement(hover: str, release: str, lift: str) -> ET.Element:
        sequence = ET.Element("Control", ID="Sequence")
        sequence.extend(copy.deepcopy(after_lift))
        executions = iter((hover, NO_CURRENT_BOX, lift))
        for node in list(sequence.iter()):
            for index, step in enumerate(node):
                node_id = step.get("ID")
                replacement = None
                if node_id == "ExecuteTrajectory":
                    replacement = next(executions)
                elif node_id == "MoveGripperAction":
                    replacement = release
                elif (
                    node_id == "CreatePoseStamped"
                    and step.get("reference_frame") == "grasp_link"
                ):
                    replacement = SUCCEED
                elif node_id in (
                    "Navigate Base to Pose",
                    "Move to Named Waypoint (JTC)",
                    "ResetPoseStampedVector",
                    "PushBackVector",
                    "PlanCartesianPath",
                    "GetCurrentPlanningScene",
                    "ValidateTrajectory",
                ):
                    replacement = SUCCEED
                if replacement is not None:
                    node[index] = ET.fromstring(replacement)
        assert (
            next(executions, None) is None
        ), "Expected hover, descent and lift executions"
        return sequence

    return _objective_xml(
        place_pose,
        ET.Element(
            "Action", ID="Script", code="placed_count := 0; released_box := false"
        ),
        placement(NO_CURRENT_BOX, NO_CURRENT_BOX, NO_CURRENT_BOX),
        placement(hover, release, lift),
    )


def _run_objective_xml(
    resource: ExecuteObjectiveResource, xml: str
) -> DoObjectiveSequence.Result:
    client = ActionClient(resource.node, DoObjectiveSequence, "/do_objective")
    try:
        assert client.wait_for_server(timeout_sec=30.0), "/do_objective unavailable"
        handle = resource.spin_until_future_complete(
            client.send_goal_async(DoObjectiveSequence.Goal(objective_xml_string=xml)),
            timeout_sec=30.0,
        )
        assert handle is not None and handle.accepted, "/do_objective rejected goal"
        result_future = handle.get_result_async()
        response = resource.spin_until_future_complete(
            result_future, timeout_sec=OBJECTIVE_XML_TIMEOUT_S
        )
        if response is None:
            handle.cancel_goal_async()
            stopped = resource.spin_until_future_complete(
                result_future, timeout_sec=30.0
            )
            assert stopped is not None, "/do_objective timed-out goal did not stop"
            raise AssertionError("/do_objective goal did not finish before timeout")
        return response.result
    finally:
        client.destroy()


def _test_scene_objects(
    resource: ExecuteObjectiveResource,
) -> dict[str, CollisionObject]:
    client = resource.node.create_client(GetPlanningScene, "/get_planning_scene")
    try:
        assert client.wait_for_service(
            timeout_sec=30.0
        ), "/get_planning_scene unavailable"
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_NAMES
            | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        )
        response = resource.spin_until_future_complete(
            client.call_async(request), timeout_sec=30.0
        )
        assert response is not None, "/get_planning_scene did not respond"
        return {
            obstacle.id: obstacle
            for obstacle in response.scene.world.collision_objects
            if obstacle.id in TEST_OBJECTS
        }
    finally:
        resource.node.destroy_client(client)


@pytest.mark.parametrize(
    "hover, release, lift, expected_boxes, expected_markers",
    [
        (
            _checked_stand_in(HOVER_MARKER, SUCCEED),
            _checked_stand_in(RELEASE_MARKER, SUCCEED),
            _checked_stand_in(LIFT_MARKER, SUCCEED),
            PLACED_BOXES,
            (HOVER_MARKER, RELEASE_MARKER, LIFT_MARKER),
        ),
        (
            _checked_stand_in(HOVER_MARKER, FAIL),
            _checked_stand_in(RELEASE_MARKER, SUCCEED),
            _checked_stand_in(LIFT_MARKER, SUCCEED),
            PLACED_BOXES[:1],
            (HOVER_MARKER,),
        ),
        (
            _checked_stand_in(HOVER_MARKER, SUCCEED),
            _checked_stand_in(RELEASE_MARKER, FAIL),
            _checked_stand_in(LIFT_MARKER, SUCCEED),
            PLACED_BOXES[:1],
            (HOVER_MARKER, RELEASE_MARKER),
        ),
        (
            _checked_stand_in(HOVER_MARKER, SUCCEED),
            _checked_stand_in(RELEASE_MARKER, SUCCEED),
            _checked_stand_in(LIFT_MARKER, FAIL),
            PLACED_BOXES,
            (HOVER_MARKER, RELEASE_MARKER, LIFT_MARKER),
        ),
    ],
    ids=["placed", "hover_fails", "release_fails", "lift_fails"],
)
def test_box_obstacle_is_retained_after_release(
    hover: str,
    release: str,
    lift: str,
    expected_boxes: tuple[str, ...],
    expected_markers: tuple[str, ...],
    execute_objective_resource: ExecuteObjectiveResource,
) -> None:
    """Preserve prior boxes on failure and register a released box even if its retreat fails."""
    try:
        result = _run_objective_xml(
            execute_objective_resource, _place_two_boxes_xml(hover, release, lift)
        )
        objects = _test_scene_objects(execute_objective_resource)
    finally:
        primary_error = sys.exc_info()[1]
        try:
            cleanup_result = _run_objective_xml(
                execute_objective_resource,
                _objective_xml(
                    *(
                        ET.Element("Action", ID="RemoveCollisionObject", object_id=box)
                        for box in TEST_OBJECTS
                    )
                ),
            )
            assert (
                cleanup_result.error_code.val == MoveItErrorCodes.SUCCESS
            ), cleanup_result.error_message
        except Exception as cleanup_error:
            if primary_error is None:
                raise
            print(f"placed_box cleanup failed: {cleanup_error}")
    placed = expected_boxes == PLACED_BOXES and lift == _checked_stand_in(
        LIFT_MARKER, SUCCEED
    )
    assert (
        result.error_code.val == MoveItErrorCodes.SUCCESS
    ) == placed, result.error_message
    assert set(objects) == set(expected_boxes + expected_markers)
    for box_id in expected_boxes:
        box = objects[box_id]
        assert box.pose.position.z == pytest.approx(RESTING_BOX_CENTER_Z, abs=1e-6)


@pytest.mark.parametrize(
    "objective_id, should_cancel",
    get_objective_pytest_params("hangar_sim", cancel_objectives, skip_objectives),
)
def test_all_objectives(
    objective_id: str,
    should_cancel: bool,
    execute_objective_resource: ExecuteObjectiveResource,
):
    """Run (or cancel) each hangar_sim objective and assert it completes without error."""
    wait_for_action_servers(
        execute_objective_resource.node,
        [name for _, name in required_action_servers],
    )
    expected_end_state_by_id = _expected_end_state_by_id(
        objective_id, execute_objective_resource
    )
    try:
        run_objective(
            objective_id,
            should_cancel,
            execute_objective_resource,
            objective_wait_time=EXECUTE_TIMEOUT_OVERRIDES_S.get(
                objective_id, DEFAULT_OBJECTIVE_WAIT_S
            ),
            expected_end_state_by_id=expected_end_state_by_id,
        )
    except AssertionError as e:
        mode = "cancel" if should_cancel else "execute"
        pytest.fail(f"Objective '{objective_id}' failed to {mode}: {e}")
    except Exception as e:
        mode = "cancel" if should_cancel else "execute"
        pytest.fail(
            f"Objective '{objective_id}' hit an unexpected error during {mode}: "
            f"{type(e).__name__}: {e}"
        )


@pytest.mark.parametrize("fail_after_release", [True, False])
def test_detection_loop_stops_after_release(
    fail_after_release: bool,
    execute_objective_resource: ExecuteObjectiveResource,
) -> None:
    """A failed post-release retreat records the placement and never enters a second pick."""
    root = ET.parse(OBJECTIVES_DIR / "move_boxes_to_loading_zone_from_waypoint.xml")
    # The real pick-loop Fallback decides whether a failed attempt fails the SubTree.
    loop_path = "./Decorator[@ID='Inverter']/Decorator[@ID='ForEach'][@vector_in='{graspable_objects}']"
    pick_loop = next(
        (
            node
            for node in root.iter("Control")
            if node.get("ID") == "Fallback" and node.find(loop_path) is not None
        ),
        None,
    )
    assert (
        pick_loop is not None
    ), "Move Boxes has no Fallback around the graspable_objects ForEach"
    pick_loop = copy.deepcopy(pick_loop)
    loop = pick_loop.find(loop_path)
    assert loop is not None
    attempt = loop.find("./Decorator/Control")
    assert attempt is not None
    # Keep the real retry controls, release guard and placement bookkeeping; no robot motion is performed.
    replacements = {
        "PlanCartesianPath",
        "ExecuteTrajectory",
        "GetCurrentPlanningScene",
        "GenerateVacuumGraspPoses",
        "ResetPoseStampedVector",
        "ResetVector",
        "PushBackVector",
        "OverridePoseOrientation",
        "CropPosesInBox",
        "GetSizeOfVector",
        "AveragePoseStampedVector",
        "TransformPose",
        "InitializeMTCTask",
        "SetupMTCCurrentState",
        "SetupMTCSetCollisionRule",
        "SetupMTCBatchPathIK",
        "ValidateTrajectory",
    }
    for parent in list(loop.iter()):
        for index, child in enumerate(list(parent)):
            node_id = child.get("ID")
            if (
                node_id == "Parallel"
                or child.tag == "SubTree"
                or node_id in replacements
            ):
                parent[index] = ET.fromstring(SUCCEED)
            elif node_id == "CreatePoseStamped":
                parent[index] = ET.fromstring(SUCCEED)
            elif node_id == "MoveGripperAction":
                parent[index] = ET.fromstring(SUCCEED)
            elif node_id == "ForEach":
                parent[index] = ET.fromstring(SUCCEED)
            elif node_id == "ScriptCondition" and child.get("code") != "!released_box":
                parent[index] = ET.fromstring(SUCCEED)
    # The count is placed after the actual guard, so a prevented second attempt cannot increment it.
    insertion = 1 if len(attempt) and attempt[0].get("code") == "!released_box" else 0
    attempt.insert(
        insertion,
        ET.Element("Action", ID="Script", code="attempt_count := attempt_count + 1"),
    )
    retreat = loop.find(".//Control[@name='Retreat before adding the obstacle']")
    assert retreat is not None
    retreat.clear()
    retreat.set("ID", "Sequence")
    retreat.append(ET.fromstring(FAIL if fail_after_release else SUCCEED))
    setup = [
        ET.Element(
            "Action",
            ID="Script",
            code="placed_count := 0; picked_box := false; released_box := false; graspable_candidate_count := 0; attempt_count := 0; candidate := 1",
        ),
        ET.Element("Action", ID="ResetVector", vector="{graspable_objects}"),
        ET.Element(
            "Action",
            ID="PushBackVector",
            input_vector="{graspable_objects}",
            element="{candidate}",
            output_vector="{graspable_objects}",
        ),
        ET.Element(
            "Action",
            ID="PushBackVector",
            input_vector="{graspable_objects}",
            element="{candidate}",
            output_vector="{graspable_objects}",
        ),
        ET.Element(
            "Action",
            ID="CreatePoseStamped",
            reference_frame="world",
            position_xyz="-4.5;8.4;0.125",
            pose_stamped="{placed_box_pose}",
        ),
    ]
    outcome = (
        ET.Element("Decorator", ID="Inverter")
        if fail_after_release
        else ET.Element("Control", ID="Sequence")
    )
    outcome.append(pick_loop)
    check = ET.Element(
        "Action",
        ID="ScriptCondition",
        code="attempt_count == 1 && placed_count == 1 && picked_box && released_box",
    )
    try:
        assert "placed_box_0" not in _test_scene_objects(execute_objective_resource)
        result = _run_objective_xml(
            execute_objective_resource, _objective_xml(*setup, outcome, check)
        )
        assert result.error_code.val == MoveItErrorCodes.SUCCESS, result.error_message
        # Both the clean and the failed retreat must leave the released box in the scene.
        assert "placed_box_0" in _test_scene_objects(execute_objective_resource)
    finally:
        primary_error = sys.exc_info()[1]
        try:
            cleanup = _run_objective_xml(
                execute_objective_resource,
                _objective_xml(
                    ET.Element(
                        "Action", ID="RemoveCollisionObject", object_id="placed_box_0"
                    )
                ),
            )
            assert (
                cleanup.error_code.val == MoveItErrorCodes.SUCCESS
            ), cleanup.error_message
        except Exception as cleanup_error:
            if primary_error is None:
                raise
            print(f"placed_box cleanup failed: {cleanup_error}")


def test_rejected_whole_body_trajectory_never_executes(
    execute_objective_resource: ExecuteObjectiveResource,
) -> None:
    """An obstacle intersecting the chassis prevents the post-validation execution marker."""
    root = ET.parse(OBJECTIVES_DIR / "move_tip_forward_-_whole_body.xml")
    sequence = root.find("./BehaviorTree/Control")
    assert sequence is not None
    steps = list(sequence)
    plan = next(node for node in steps if node.get("ID") == "PlanCartesianPath")
    plan_index = steps.index(plan)
    # Use the real plan, scene fetch and validation, omitting perception and replacing execution with a marker.
    tested = copy.deepcopy(steps[plan_index:])
    for index, node in enumerate(tested):
        if node.get("ID") == "ExecuteTrajectory":
            tested[index] = ET.Element("Action", ID="Script", code="executed := true")
    scene_index = next(
        (
            index
            for index, node in enumerate(tested)
            if node.get("ID") == "GetCurrentPlanningScene"
        ),
        None,
    )
    assert (
        scene_index is not None
    ), "Move Tip Forward - Whole Body fetches no planning scene after planning"
    # Planning and the scene fetch must succeed, so only validation can stop the marker.
    plan_and_scene, validate_and_execute = (
        tested[: scene_index + 1],
        tested[scene_index + 1 :],
    )
    obstacle = "validation_test_chassis"
    start = [
        ET.Element("Action", ID="ResetPlanningSceneObjects"),
        ET.Element("Action", ID="Script", code="executed := false"),
        ET.Element(
            "Action",
            ID="CreatePoseStamped",
            reference_frame="grasp_link",
            position_xyz="0;0;0.03",
            pose_stamped="{target_pose}",
        ),
        ET.Element(
            "Action",
            ID="TransformPoseFrame",
            input_pose="{target_pose}",
            target_frame_id="world",
            output_pose="{target_pose}",
        ),
        ET.Element("Action", ID="ResetVector", vector="{path}"),
        ET.Element(
            "Action",
            ID="PushBackVector",
            input_vector="{path}",
            element="{target_pose}",
            output_vector="{path}",
        ),
    ]
    add_obstacle = [
        ET.Element(
            "Action",
            ID="CreatePoseStamped",
            reference_frame="chassis_link",
            pose_stamped="{obstacle_pose}",
        ),
        ET.Element(
            "Action",
            ID="AddCollisionMesh",
            object_id=obstacle,
            mesh_file_path="package://hangar_sim/objectives/box.stl",
            pose="{obstacle_pose}",
            scale="1;1;1",
            overwrite="true",
        ),
    ]
    # Control: the same trajectory validates and reaches the marker before the obstacle exists.
    control = copy.deepcopy(validate_and_execute) + [
        ET.Element("Action", ID="ScriptCondition", code="executed"),
        ET.Element("Action", ID="Script", code="executed := false"),
    ]
    attempt = ET.Element("Control", ID="Sequence")
    attempt.extend(validate_and_execute)
    expect_failure = ET.Element("Decorator", ID="Inverter")
    expect_failure.append(attempt)
    try:
        result = _run_objective_xml(
            execute_objective_resource,
            _objective_xml(
                *start,
                *plan_and_scene,
                *control,
                *add_obstacle,
                *copy.deepcopy(plan_and_scene[1:]),
                expect_failure,
                ET.Element("Action", ID="ScriptCondition", code="!executed"),
            ),
        )
        assert result.error_code.val == MoveItErrorCodes.SUCCESS, result.error_message
    finally:
        primary_error = sys.exc_info()[1]
        try:
            cleanup = _run_objective_xml(
                execute_objective_resource,
                _objective_xml(
                    ET.Element("Action", ID="RemoveCollisionObject", object_id=obstacle)
                ),
            )
            assert (
                cleanup.error_code.val == MoveItErrorCodes.SUCCESS
            ), cleanup.error_message
        except Exception as cleanup_error:
            if primary_error is None:
                raise
            print(f"{obstacle} cleanup failed: {cleanup_error}")
