# Copyright 2026 PickNik Inc.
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

"""Duo velocity conversion and fail-closed command callbacks using real ROS messages."""

import importlib.util
import math
import re
import sys
import time
from pathlib import Path

import yaml

import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, TwistStamped
from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch_ros.actions import Node as LaunchNode
from moveit_pro_controllers_msgs.msg import VelocityForceCommand
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from base_twist_to_planar import (
    BaseTwistToPlanar,
    command_owner,
    planar_velocities,
    safe_command,
    validate_priority,
)  # noqa: E402


def twist(vx=0.0, vy=0.0, wz=0.0):
    """Construct a body-frame command with no unsupported axes."""
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = vx, vy, wz
    return msg


DEFAULT_PRIORITY = ("teleop", "undock", "cmd_vel", "nav2")
ARBITRATION_YAML = (
    Path(__file__).resolve().parents[1] / "config/base_command_arbitration.yaml"
)


@pytest.mark.parametrize(
    "priority, active, owner",
    [
        (DEFAULT_PRIORITY, {"teleop", "undock", "cmd_vel", "nav2"}, "teleop"),
        (DEFAULT_PRIORITY, {"undock", "cmd_vel", "nav2"}, "undock"),
        (DEFAULT_PRIORITY, {"cmd_vel", "nav2"}, "cmd_vel"),
        (DEFAULT_PRIORITY, {"nav2"}, "nav2"),
        (DEFAULT_PRIORITY, {"teleop"}, "teleop"),
        (DEFAULT_PRIORITY, set(), "nav2"),
        (("teleop", "undock", "nav2", "cmd_vel"), {"cmd_vel", "nav2"}, "nav2"),
        (("teleop", "undock", "nav2", "cmd_vel"), set(), "cmd_vel"),
        (("undock", "teleop", "cmd_vel", "nav2"), {"teleop", "undock"}, "undock"),
        (("undock", "teleop", "cmd_vel", "nav2"), {"teleop", "nav2"}, "teleop"),
        (("nav2", "cmd_vel", "teleop", "undock"), {"teleop", "undock", "nav2"}, "nav2"),
        (("nav2", "cmd_vel", "teleop", "undock"), set(), "undock"),
    ],
)
def test_highest_priority_active_source_owns_the_base(priority, active, owner) -> None:
    """With nothing active the lowest-priority source owns the base, so the default idles on nav2."""
    flags = {source: source in active for source in DEFAULT_PRIORITY}
    assert command_owner(validate_priority(priority), flags) == owner


@pytest.mark.parametrize(
    "priority",
    [
        ["teleop", "undock", "external"],
        ["teleop", "undock", "cmd_vel"],
        ["teleop", "undock", "cmd_vel", "nav2", "nav2"],
        ["teleop", "teleop", "cmd_vel", "nav2"],
        ["teleop", "undock", "cmd_vel", "external"],
        ["Teleop", "undock", "cmd_vel", "nav2"],
    ],
)
def test_source_priority_must_name_each_source_once(priority) -> None:
    """An order that drops, repeats or misnames a source is refused, in the helper and at node startup."""
    with pytest.raises(
        ValueError, match="source_priority must list teleop, undock, cmd_vel, nav2"
    ):
        validate_priority(priority)
    rclpy.init()
    try:
        with pytest.raises(ValueError, match="source_priority must list"):
            BaseTwistToPlanar(
                parameter_overrides=[
                    Parameter("max_linear_velocity", value=0.35),
                    Parameter("max_angular_velocity", value=0.5),
                    Parameter("source_priority", Parameter.Type.STRING_ARRAY, priority),
                ]
            )
    finally:
        rclpy.shutdown()


def test_node_loads_the_shipped_arbitration_yaml_as_its_defaults() -> None:
    """The launched parameters file sets the node's defaults, so loading it changes no behavior."""
    params = yaml.safe_load(ARBITRATION_YAML.read_text())["base_twist_to_planar"][
        "ros__parameters"
    ]
    assert params["source_priority"] == list(DEFAULT_PRIORITY)
    rclpy.init()
    try:
        names = [
            "source_priority",
            "teleop.topic",
            "teleop.hold_sec",
            "undock.topic",
            "cmd_vel.topic",
            "nav2.topic",
            "twist_timeout_sec",
        ]
        defaults = BaseTwistToPlanar(
            parameter_overrides=[
                Parameter("max_linear_velocity", value=0.35),
                Parameter("max_angular_velocity", value=0.5),
            ]
        )
        loaded = BaseTwistToPlanar(
            cli_args=["--ros-args", "--params-file", str(ARBITRATION_YAML)],
            parameter_overrides=[
                Parameter("max_linear_velocity", value=0.35),
                Parameter("max_angular_velocity", value=0.5),
            ],
        )
        assert [p.value for p in loaded.get_parameters(names)] == [
            p.value for p in defaults.get_parameters(names)
        ]

        def dotted(tree, prefix=""):
            for key, value in tree.items():
                if isinstance(value, dict):
                    yield from dotted(value, f"{prefix}{key}.")
                else:
                    yield f"{prefix}{key}"

        ignored = [name for name in dotted(params) if not loaded.has_parameter(name)]
        assert not ignored, f"The node does not declare {ignored}"
        defaults.destroy_node()
        loaded.destroy_node()
    finally:
        rclpy.shutdown()


def test_driver_launch_passes_the_installed_arbitration_yaml_to_the_bridge() -> None:
    """The launched base_twist_to_planar process is handed the installed arbitration file."""
    share = Path(get_package_share_directory("market_sim"))
    spec = importlib.util.spec_from_file_location(
        "robot_drivers_to_persist_sim",
        share / "launch/sim/robot_drivers_to_persist_sim.launch.py",
    )
    launch_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch_module)
    bridges = [
        entity
        for entity in launch_module.generate_launch_description().entities
        if isinstance(entity, LaunchNode)
        and entity.node_executable == "base_twist_to_planar.py"
    ]
    assert len(bridges) == 1
    context = LaunchContext()
    bridges[0]._perform_substitutions(context)
    assert bridges[0].node_name.rsplit("/", 1)[-1] == "base_twist_to_planar"
    context.extend_locals({"ros_specific_arguments": {"name": "", "ns": ""}})
    cmd = [perform_substitutions(context, part) for part in bridges[0].cmd]
    params_files = [
        cmd[i + 1] for i, arg in enumerate(cmd[:-1]) if arg == "--params-file"
    ]
    assert str(share / "config/base_command_arbitration.yaml") in params_files


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf])
def test_nonfinite_conversion_is_rejected(value) -> None:
    """Invalid commanded velocity or heading cannot reach an actuator."""
    with pytest.raises(ValueError, match="non-finite"):
        planar_velocities(value, 0.0, 0.0, 0.0)
    assert safe_command(twist(vy=value), 0.0, 0.0, 0.0, 0.5, 0.35, 0.5) == [0.0] * 3
    assert safe_command(twist(vx=0.2), value, 0.0, 0.0, 0.5, 0.35, 0.5) == [0.0] * 3


@pytest.mark.parametrize(
    "command_age, feedback_age",
    [(-1e-6, 0.0), (0.500001, 0.0), (0.0, -1e-6), (0.0, 0.500001), (math.nan, 0.0)],
)
def test_stale_or_future_command_and_feedback_stop(command_age, feedback_age) -> None:
    """Both timestamps must fall within the inclusive watchdog window."""
    assert (
        safe_command(twist(vx=0.2), 0.0, command_age, feedback_age, 0.5, 0.35, 0.5)
        == [0.0] * 3
    )


def test_missing_command_or_feedback_stops() -> None:
    """A valid command alone or feedback alone cannot produce motion."""
    assert safe_command(None, 0.0, 0.0, 0.0, 0.5, 0.35, 0.5) == [0.0] * 3
    assert safe_command(twist(vx=0.2), None, 0.0, 0.0, 0.5, 0.35, 0.5) == [0.0] * 3


def test_nonplanar_command_stops() -> None:
    """Unsupported degrees of freedom must not be silently discarded."""
    msg = twist(vx=0.2)
    msg.angular.x = 0.1
    assert safe_command(msg, 0.0, 0.0, 0.0, 0.5, 0.35, 0.5) == [0.0] * 3


@pytest.mark.parametrize("age", [0.0, 0.5 - 1e-6, 0.5])
def test_fresh_command_at_watchdog_boundary_is_accepted(age) -> None:
    """The exact watchdog boundary is accepted; later samples are rejected separately."""
    assert safe_command(twist(vx=0.2), 0.0, age, age, 0.5, 0.35, 0.5) == [0.2, 0.0, 0.0]


def test_vector_speed_and_yaw_rate_are_bounded() -> None:
    """Diagonal commands retain direction without exceeding the planar speed limit."""
    command = safe_command(twist(3.0, 4.0, -2.0), 0.0, 0.0, 0.0, 0.5, 0.35, 0.5)
    assert command == pytest.approx([0.21, 0.28, -0.5])
    assert math.hypot(*command[:2]) == pytest.approx(0.35)


def test_forward_command_follows_the_heading() -> None:
    """A body-forward command follows the raw actuator heading."""
    assert planar_velocities(0.3, 0.0, 0.0, math.pi / 2) == pytest.approx(
        [0.0, 0.3, 0.0]
    )


def test_sideways_command_is_rotated_and_turn_passes_through() -> None:
    """Lateral and yaw commands remain independent for the omnidirectional base."""
    assert planar_velocities(0.0, 0.2, 0.5, math.pi) == pytest.approx([0.0, -0.2, 0.5])


@pytest.mark.parametrize("wz", [0.0, 0.4])
@pytest.mark.parametrize("sx,sy", [(1, 1), (-1, 1), (1, -1), (-1, -1)])
def test_regression_mppi_diagonal_feasible_commands_match_applied_velocity(
    wz, sx, sy
) -> None:
    """MPPI's feasible rectangle must never request a vector that the bridge scales down."""
    package = Path(__file__).resolve().parents[1]
    params = yaml.safe_load((package / "params/nav2_params.yaml").read_text())
    controller = params["controller_server"]["ros__parameters"]["FollowPath"]
    limits = yaml.safe_load(
        (package / "config/control/mobile_fr3_duo.ros2_control.yaml").read_text()
    )["base_jvc"]["ros__parameters"]["max_joint_velocity"]
    vx = controller["vx_max"] if sx > 0 else controller["vx_min"]
    vy = sy * controller["vy_max"]
    assert math.hypot(vx, vy) <= min(limits[:2])
    smoother = params["velocity_smoother"]["ros__parameters"]
    assert smoother["max_velocity"][:2] == [controller["vx_max"], controller["vy_max"]]
    assert smoother["min_velocity"][:2] == [controller["vx_min"], -controller["vy_max"]]
    for yaw in (0.0, math.pi / 3):
        predicted = planar_velocities(vx, vy, wz, yaw)
        applied = safe_command(
            twist(vx, vy, wz), yaw, 0.0, 0.0, 0.5, min(limits[:2]), limits[2]
        )
        assert applied == pytest.approx(predicted)


def test_regression_undock_owns_competing_commands_until_release() -> None:
    """Real competing publishers cannot overwrite reverse/zero while undock owns the command."""
    rclpy.init()
    node = BaseTwistToPlanar(
        parameter_overrides=[
            Parameter("max_linear_velocity", value=0.35),
            Parameter("max_angular_velocity", value=0.5),
        ]
    )
    peer = Node("undock_competitor_test")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    acquire = peer.create_client(Trigger, "/market_sim/acquire_undock")
    release = peer.create_client(Trigger, "/market_sim/release_undock")
    nav = peer.create_publisher(Twist, "/nav2_cmd_vel", 10)
    stamped_pub = peer.create_publisher(TwistStamped, "/cmd_vel", 10)
    undock = peer.create_publisher(
        VelocityForceCommand, "/market_sim/undock_velocity_command", 10
    )
    feedback = peer.create_publisher(
        JointState, "/base_state_broadcaster/joint_states", qos_profile_sensor_data
    )
    ready = peer.create_publisher(Bool, "/market_sim/localization_ready", 10)
    reset_hold = peer.create_publisher(
        Bool,
        "/market_sim/reset_controller_hold",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    output = []
    peer.create_subscription(
        Float64MultiArray,
        "/base_jgvc/commands",
        lambda msg: output.append(list(msg.data)),
        10,
    )
    velocity = -0.25
    age = 0
    frame = "base_link"
    send_undock = True
    send_external = True

    def publish():
        state = JointState(name=["planar_theta"], position=[0.0])
        state.header.stamp = peer.get_clock().now().to_msg()
        feedback.publish(state)
        ready.publish(Bool(data=True))
        reset_hold.publish(Bool(data=False))
        if send_undock:
            command = VelocityForceCommand()
            command.header.stamp = peer.get_clock().now().to_msg()
            command.header.stamp.sec -= age
            command.control_frame_id = frame
            command.velocity_controlled_axes.x = True
            command.velocity_controlled_axes.y = True
            command.velocity_controlled_axes.rz = True
            command.twist = twist(velocity)
            undock.publish(command)
        if send_external:
            nav.publish(twist(0.2))
            stamped = TwistStamped()
            stamped.header.frame_id = "base_link"
            stamped.header.stamp = peer.get_clock().now().to_msg()
            stamped.twist = twist(0.2)
            stamped_pub.publish(stamped)

    peer.create_timer(0.01, publish)

    def until(predicate):
        deadline = time.monotonic() + 2.0
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)
        assert (
            predicate()
        ), "Undock command interface did not reach its expected observable state"

    def call(client):
        until(client.service_is_ready)
        result = client.call_async(Trigger.Request())
        until(result.done)
        return result.result()

    def holds(expected):
        until(
            lambda: len(output) >= 2
            and output[-1] == pytest.approx(expected)
            and output[-2] == pytest.approx(expected)
        )
        output.clear()
        deadline = time.monotonic() + 0.15
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)
        assert output and all(command == pytest.approx(expected) for command in output)

    try:
        until(
            lambda: nav.get_subscription_count() > 0
            and stamped_pub.get_subscription_count() > 0
            and undock.get_subscription_count() > 0
        )
        holds([0.2, 0.0, 0.0])
        assert call(acquire).success
        assert not call(acquire).success
        holds([-0.25, 0.0, 0.0])
        velocity = 0.0
        holds([0.0] * 3)
        frame = "map"
        velocity = -0.25
        holds([0.0] * 3)
        frame = "base_link"
        age = 2
        holds([0.0] * 3)
        send_undock = False
        # Ownership stays held when the publisher is silent, rather than yielding on watchdog expiry.
        deadline = time.monotonic() + 0.55
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)
        holds([0.0] * 3)
        send_external = False
        assert call(release).success
        holds([0.0] * 3)
        send_undock = True
        age = 0
        holds([0.0] * 3)
        send_external = True
        holds([0.2, 0.0, 0.0])
    finally:
        executor.shutdown()
        node.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()


def test_command_callbacks_gate_reset_reject_frames_and_expire_feedback() -> None:
    """The deployed node holds zero until localization is ready and rejects unusable messages."""
    rclpy.init()
    node = BaseTwistToPlanar(
        parameter_overrides=[
            Parameter("max_linear_velocity", value=0.35),
            Parameter("max_angular_velocity", value=0.5),
        ]
    )
    peer = Node("base_command_test_peer")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    output = []
    peer.create_subscription(
        Float64MultiArray,
        "/base_jgvc/commands",
        lambda msg: output.append(list(msg.data)),
        10,
    )
    command_pub = peer.create_publisher(Twist, "/nav2_cmd_vel", 10)
    stamped_pub = peer.create_publisher(TwistStamped, "/cmd_vel", 10)
    undock_pub = peer.create_publisher(
        VelocityForceCommand, "/market_sim/undock_velocity_command", 10
    )
    feedback_pub = peer.create_publisher(
        JointState, "/base_state_broadcaster/joint_states", qos_profile_sensor_data
    )
    ready_pub = peer.create_publisher(Bool, "/market_sim/localization_ready", 10)
    acquire = peer.create_client(Trigger, "/market_sim/acquire_undock")
    reset_hold_pub = peer.create_publisher(
        Bool,
        "/market_sim/reset_controller_hold",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )

    def exercise(
        *,
        ready,
        stamped_frame=None,
        feedback_age=0,
        missing_joint=False,
        reset_hold=False,
        undock=False,
        command_age=0,
        invalidate_undock=None,
    ):
        output.clear()
        deadline = time.monotonic() + 0.15
        while time.monotonic() < deadline:
            state = JointState()
            state.name = ["wrong_joint" if missing_joint else "planar_theta"]
            state.position = [math.pi / 2]
            state.header.stamp = peer.get_clock().now().to_msg()
            state.header.stamp.sec -= feedback_age
            feedback_pub.publish(state)
            if reset_hold is not None:
                reset_hold_pub.publish(Bool(data=reset_hold))
            if ready is not None:
                ready_pub.publish(Bool(data=ready))
            if undock:
                msg = VelocityForceCommand()
                msg.header.stamp = peer.get_clock().now().to_msg()
                msg.header.stamp.sec -= command_age
                msg.control_frame_id = "base_link"
                msg.control_frame_offset.rotation.w = 1.0
                msg.velocity_controlled_axes.x = True
                msg.velocity_controlled_axes.y = True
                msg.velocity_controlled_axes.rz = True
                msg.twist = twist(vy=0.2)
                if invalidate_undock is not None:
                    invalidate_undock(msg)
                undock_pub.publish(msg)
            elif stamped_frame is None:
                command_pub.publish(twist(vy=0.2))
            else:
                msg = TwistStamped()
                msg.header.frame_id = stamped_frame
                msg.header.stamp = peer.get_clock().now().to_msg()
                msg.twist = twist(vy=0.2)
                stamped_pub.publish(msg)
            executor.spin_once(timeout_sec=0.005)
        assert (
            output
        ), "The command timer must publish a zero command even when inputs fail"
        return output[-1]

    try:
        assert exercise(ready=None) == [0.0] * 3
        assert exercise(ready=False) == [0.0] * 3
        assert exercise(ready=True) == pytest.approx([-0.2, 0.0, 0.0])
        assert exercise(ready=True, stamped_frame="map") == [0.0] * 3
        assert exercise(ready=True, stamped_frame="base_link") == pytest.approx(
            [-0.2, 0.0, 0.0]
        )
        assert exercise(ready=True, missing_joint=True) == [0.0] * 3
        assert exercise(ready=True, feedback_age=2) == [0.0] * 3
        assert exercise(ready=True, reset_hold=True) == [0.0] * 3
        assert exercise(ready=True, reset_hold=False) == pytest.approx([-0.2, 0.0, 0.0])
        assert exercise(ready=False) == [0.0] * 3
        owned = acquire.call_async(Trigger.Request())
        deadline = time.monotonic() + 2.0
        while not owned.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        assert owned.done() and owned.result().success
        assert exercise(ready=False, undock=True) == [0.0] * 3
        assert exercise(ready=True, undock=True) == pytest.approx([-0.2, 0.0, 0.0])
        assert exercise(ready=True, undock=True, command_age=2) == [0.0] * 3
        assert exercise(ready=True, undock=True, command_age=-2) == [0.0] * 3
        assert exercise(ready=True, undock=True, feedback_age=2) == [0.0] * 3
        for invalidate in (
            lambda msg: setattr(msg, "control_frame_id", "map"),
            lambda msg: setattr(msg.force_controlled_axes, "x", True),
            lambda msg: setattr(msg.velocity_controlled_axes, "rz", False),
            lambda msg: setattr(msg.control_frame_offset.rotation, "z", 0.1),
            lambda msg: setattr(msg.control_frame_offset.translation, "x", 0.1),
            lambda msg: setattr(msg.wrench.force, "x", 0.1),
            lambda msg: setattr(msg, "wrench_gain", 0.1),
            lambda msg: setattr(msg, "nullspace_component", [0.1]),
            lambda msg: setattr(msg.twist.linear, "x", math.nan),
            lambda msg: setattr(msg.twist.angular, "x", 0.1),
        ):
            assert (
                exercise(ready=True, undock=True, invalidate_undock=invalidate)
                == [0.0] * 3
            )
        assert (
            exercise(
                ready=True,
                undock=True,
                invalidate_undock=lambda msg: setattr(msg, "twist", Twist()),
            )
            == [0.0] * 3
        )
        assert exercise(ready=False, undock=True) == [0.0] * 3
    finally:
        executor.shutdown()
        node.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()


ARBITRATION_LABELS = {
    "C": [0.2, 0.0, 0.0],  # /cmd_vel
    "N": [0.15, 0.0, 0.0],  # Nav2
    "U": [-0.25, 0.0, 0.0],  # undock
    "T": [0.0, 0.1, 0.0],  # teleop
    "Z": [0.0, 0.0, 0.0],
}
# The test peers publish every PEER_PERIOD_SEC. A slow source publishes once every SLOW_SOURCE_TICKS
# of those, slower than the bridge's 50 Hz tick, so a lower source streaming every period would drive
# first if the slow source's activity were lost while a higher source outranked it.
PEER_PERIOD_SEC = 0.01
SLOW_SOURCE_TICKS = 15
SLOW_SOURCE_PERIOD_SEC = PEER_PERIOD_SEC * SLOW_SOURCE_TICKS


def test_teleop_outranks_undock_and_cmd_vel_with_zero_on_every_handover() -> None:
    """Teleop takes the base from cmd_vel and undock, and each resumes ahead of Nav2 only after the hold and a zero."""
    hold = 0.8
    rclpy.init()
    node = BaseTwistToPlanar(
        parameter_overrides=[
            Parameter("max_linear_velocity", value=0.35),
            Parameter("max_angular_velocity", value=0.5),
            Parameter("teleop.hold_sec", value=hold),
        ]
    )
    peer = Node("arbitration_test_peer")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    acquire = peer.create_client(Trigger, "/market_sim/acquire_undock")
    release = peer.create_client(Trigger, "/market_sim/release_undock")
    nav = peer.create_publisher(Twist, "/nav2_cmd_vel", 10)
    stamped_pub = peer.create_publisher(TwistStamped, "/cmd_vel", 10)
    teleop = peer.create_publisher(TwistStamped, "/market_sim/teleop_cmd_vel", 10)
    undock = peer.create_publisher(
        VelocityForceCommand, "/market_sim/undock_velocity_command", 10
    )
    feedback = peer.create_publisher(
        JointState, "/base_state_broadcaster/joint_states", qos_profile_sensor_data
    )
    ready = peer.create_publisher(Bool, "/market_sim/localization_ready", 10)
    reset_hold = peer.create_publisher(
        Bool,
        "/market_sim/reset_controller_hold",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    owners = []
    peer.create_subscription(
        String,
        "/market_sim/base_command_owner",
        lambda msg: owners.append(msg.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    output = []

    def record(msg):
        data = list(msg.data)
        label = next(
            (k for k, v in ARBITRATION_LABELS.items() if data == pytest.approx(v)),
            "?",
        )
        output.append((time.monotonic(), label))

    peer.create_subscription(Float64MultiArray, "/base_jgvc/commands", record, 10)
    state = {
        "teleop": False,
        "teleop_frame": "",
        "external": True,
        "undock": True,
        "ticks": 0,
    }

    def publish():
        now = peer.get_clock().now().to_msg()
        encoder = JointState(name=["planar_theta"], position=[0.0])
        encoder.header.stamp = now
        feedback.publish(encoder)
        ready.publish(Bool(data=True))
        reset_hold.publish(Bool(data=False))
        state["ticks"] += 1
        if state["external"]:
            nav.publish(twist(0.15))
        if state["external"] and state["ticks"] % SLOW_SOURCE_TICKS == 0:
            stamped = TwistStamped()
            stamped.header.frame_id = "base_link"
            stamped.header.stamp = now
            stamped.twist = twist(0.2)
            stamped_pub.publish(stamped)
        if state["undock"]:
            command = VelocityForceCommand()
            command.header.stamp = now
            command.control_frame_id = "base_link"
            command.velocity_controlled_axes.x = True
            command.velocity_controlled_axes.y = True
            command.velocity_controlled_axes.rz = True
            command.twist = twist(-0.25)
            undock.publish(command)
        if state["teleop"]:
            # The BaseJog Behavior leaves frame_id empty.
            jog = TwistStamped()
            jog.header.frame_id = state["teleop_frame"]
            jog.header.stamp = now
            jog.twist = twist(vy=0.1)
            teleop.publish(jog)

    peer.create_timer(PEER_PERIOD_SEC, publish)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)

    def until(predicate, seconds=3.0):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)
        assert predicate(), "The bridge did not reach its expected command"

    def settle(label):
        until(lambda: [entry[1] for entry in output[-3:]] == [label] * 3)

    def phase(label, pattern, start=None):
        """Record from `start` (default now) until `label` is steady; the whole phase must match `pattern`."""
        start = len(output) if start is None else start
        until(
            lambda: len(output) - start >= 3
            and [entry[1] for entry in output[-3:]] == [label] * 3
        )
        spin(0.1)
        labels = "".join(entry[1] for entry in output[start:])
        assert re.fullmatch(pattern, labels), re.sub(r"(.)\1+", r"\1", labels)
        return start

    def call(client):
        until(client.service_is_ready)
        result = client.call_async(Trigger.Request())
        until(result.done)
        return result.result()

    def owner_is(expected):
        until(lambda: owners[-1:] == [expected])
        return True

    try:
        until(
            lambda: teleop.get_subscription_count() > 0
            and nav.get_subscription_count() > 0
            and undock.get_subscription_count() > 0
        )
        settle("C")
        assert owner_is("cmd_vel")

        # Teleop outranks Nav2 and other /cmd_vel clients, through a zero.
        state["teleop"] = True
        phase("T", r"C*Z+T+")
        assert owner_is("teleop")

        # A teleop message in another frame keeps teleop's ownership but commands zero.
        state["teleop_frame"] = "map"
        phase("Z", r"T*Z+")
        spin(hold + 0.2)
        assert {entry[1] for entry in output[-20:]} == {"Z"}
        state["teleop_frame"] = "base_link"
        phase("T", r"Z*T+")

        # Silence: the teleop command goes stale, and the next source resumes only after the hold and a zero.
        state["teleop"] = False
        stopped = time.monotonic()
        start = phase("C", r"T*Z+C+")
        resumed = next(t for t, label in output[start:] if label == "C")
        assert hold <= resumed - stopped <= hold + SLOW_SOURCE_PERIOD_SEC + 0.3
        assert owner_is("cmd_vel")

        # Undock still owns the base against cmd_vel and nav2.
        start = len(output)
        assert call(acquire).success
        phase("U", r"C*Z+U+", start)
        assert owner_is("undock")

        # Teleop overrides the undock in progress, and the undock resumes after the hold.
        state["teleop"] = True
        phase("T", r"U*Z+T+")
        state["teleop"] = False
        stopped = time.monotonic()
        start = phase("U", r"T*Z+U+")
        resumed = next(t for t, label in output[start:] if label == "U")
        assert hold <= resumed - stopped <= hold + 0.3

        # A release while teleop owns the base does not interrupt teleop.
        state["teleop"] = True
        phase("T", r"U*Z+T+")
        assert call(release).success
        spin(0.2)
        assert output[-1][1] == "T" and owner_is("teleop")
        state["teleop"] = False
        phase("C", r"T*Z+C+")

        labels = re.sub(r"(.)\1+", r"\1", "".join(entry[1] for entry in output))
        assert "?" not in labels
        assert not re.search(r"[CNTU][CNTU]", labels), labels
        assert owner_is("cmd_vel")
    finally:
        executor.shutdown()
        node.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()


def test_configured_order_puts_undock_above_teleop_on_a_configured_topic() -> None:
    """With undock first, a joystick cannot take the base mid-undock and only drives once the undock releases."""
    rclpy.init()
    node = BaseTwistToPlanar(
        parameter_overrides=[
            Parameter("max_linear_velocity", value=0.35),
            Parameter("max_angular_velocity", value=0.5),
            Parameter("teleop.hold_sec", value=0.5),
            Parameter("source_priority", value=["undock", "teleop", "cmd_vel", "nav2"]),
            Parameter("teleop.topic", value="/joystick/cmd_vel"),
        ]
    )
    peer = Node("configured_order_test_peer")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    acquire = peer.create_client(Trigger, "/market_sim/acquire_undock")
    release = peer.create_client(Trigger, "/market_sim/release_undock")
    joystick = peer.create_publisher(TwistStamped, "/joystick/cmd_vel", 10)
    nav = peer.create_publisher(Twist, "/nav2_cmd_vel", 10)
    default_topic = peer.create_publisher(
        TwistStamped, "/market_sim/teleop_cmd_vel", 10
    )
    undock = peer.create_publisher(
        VelocityForceCommand, "/market_sim/undock_velocity_command", 10
    )
    feedback = peer.create_publisher(
        JointState, "/base_state_broadcaster/joint_states", qos_profile_sensor_data
    )
    ready = peer.create_publisher(Bool, "/market_sim/localization_ready", 10)
    reset_hold = peer.create_publisher(
        Bool,
        "/market_sim/reset_controller_hold",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    output = []

    def record(msg):
        data = list(msg.data)
        output.append(
            next(
                (k for k, v in ARBITRATION_LABELS.items() if data == pytest.approx(v)),
                "?",
            )
        )

    peer.create_subscription(Float64MultiArray, "/base_jgvc/commands", record, 10)
    state = {"joystick": True, "default_topic": False, "nav2": False, "ticks": 0}

    def publish():
        now = peer.get_clock().now().to_msg()
        encoder = JointState(name=["planar_theta"], position=[0.0])
        encoder.header.stamp = now
        feedback.publish(encoder)
        ready.publish(Bool(data=True))
        reset_hold.publish(Bool(data=False))
        command = VelocityForceCommand()
        command.header.stamp = now
        command.control_frame_id = "base_link"
        command.velocity_controlled_axes.x = True
        command.velocity_controlled_axes.y = True
        command.velocity_controlled_axes.rz = True
        command.twist = twist(-0.25)
        undock.publish(command)
        state["ticks"] += 1
        if state["nav2"]:
            nav.publish(twist(0.15))
        jog = TwistStamped()
        jog.header.stamp = now
        jog.twist = twist(vy=0.1)
        if state["joystick"] and state["ticks"] % SLOW_SOURCE_TICKS == 0:
            joystick.publish(jog)
        if state["default_topic"]:
            default_topic.publish(jog)

    peer.create_timer(PEER_PERIOD_SEC, publish)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)

    def until(predicate, seconds=3.0):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)
        assert predicate(), "The bridge did not reach its expected command"

    def phase(label, pattern, start=None):
        start = len(output) if start is None else start
        until(lambda: len(output) - start >= 3 and output[-3:] == [label] * 3)
        spin(0.2)
        labels = "".join(output[start:])
        assert re.fullmatch(pattern, labels), re.sub(r"(.)\1+", r"\1", labels)

    def call(client):
        until(client.service_is_ready)
        result = client.call_async(Trigger.Request())
        until(result.done)
        return result.result()

    try:
        until(lambda: joystick.get_subscription_count() > 0)
        # The joystick on its configured topic drives the base while no undock is active.
        phase("T", r"Z*T+")
        # The undock outranks it: the joystick and Nav2 keep publishing but are discarded until
        # release, when the joystick takes the base ahead of Nav2.
        state["nav2"] = True
        start = len(output)
        assert call(acquire).success
        phase("U", r"T*Z+U+", start)
        spin(1.0)
        assert set(output[-40:]) == {"U"}
        start = len(output)
        assert call(release).success
        phase("T", r"U*Z+T+", start)
        # The default topic is not subscribed once teleop.topic names another one.
        state["nav2"] = False
        state["joystick"], state["default_topic"] = False, True
        phase("Z", r"T*Z+")
        spin(0.8)
        assert set(output[-30:]) == {"Z"}
        labels = re.sub(r"(.)\1+", r"\1", "".join(output))
        assert "?" not in labels and not re.search(r"[NTU][NTU]", labels), labels
    finally:
        executor.shutdown()
        node.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(
    "priority, winner",
    [
        (["teleop", "undock", "cmd_vel", "nav2"], "C"),
        (["teleop", "undock", "nav2", "cmd_vel"], "N"),
    ],
)
def test_cmd_vel_and_nav2_are_ranked_separately(priority, winner) -> None:
    """The higher of cmd_vel and nav2 takes the base from the other, which resumes through zeros once it is idle."""
    rclpy.init()
    node = BaseTwistToPlanar(
        parameter_overrides=[
            Parameter("max_linear_velocity", value=0.35),
            Parameter("max_angular_velocity", value=0.5),
            Parameter("source_priority", value=priority),
        ]
    )
    peer = Node("cmd_vel_nav2_test_peer")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    nav = peer.create_publisher(Twist, "/nav2_cmd_vel", 10)
    stamped_pub = peer.create_publisher(TwistStamped, "/cmd_vel", 10)
    feedback = peer.create_publisher(
        JointState, "/base_state_broadcaster/joint_states", qos_profile_sensor_data
    )
    ready = peer.create_publisher(Bool, "/market_sim/localization_ready", 10)
    reset_hold = peer.create_publisher(
        Bool,
        "/market_sim/reset_controller_hold",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    labels = {"N": [0.15, 0.0, 0.0], "C": [0.0, 0.0, 0.3], "Z": [0.0, 0.0, 0.0]}
    output = []
    peer.create_subscription(
        Float64MultiArray,
        "/base_jgvc/commands",
        lambda msg: output.append(
            next(
                (k for k, v in labels.items() if list(msg.data) == pytest.approx(v)),
                "?",
            )
        ),
        10,
    )
    state = {"nav2": False, "cmd_vel": False}

    def publish():
        now = peer.get_clock().now().to_msg()
        encoder = JointState(name=["planar_theta"], position=[0.0])
        encoder.header.stamp = now
        feedback.publish(encoder)
        ready.publish(Bool(data=True))
        reset_hold.publish(Bool(data=False))
        if state["nav2"]:
            nav.publish(twist(0.15))
        if state["cmd_vel"]:
            stamped = TwistStamped()
            stamped.header.frame_id = "base_link"
            stamped.header.stamp = now
            stamped.twist = twist(wz=0.3)
            stamped_pub.publish(stamped)

    peer.create_timer(0.01, publish)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.005)

    def phase(label, pattern):
        start = len(output)
        deadline = time.monotonic() + 3.0
        while not (len(output) - start >= 3 and output[-3:] == [label] * 3):
            assert time.monotonic() < deadline, "".join(output[start:])
            executor.spin_once(timeout_sec=0.005)
        spin(0.2)
        seen = "".join(output[start:])
        assert re.fullmatch(pattern, seen), re.sub(r"(.)\1+", r"\1", seen)

    loser = "N" if winner == "C" else "C"
    try:
        # The lower source drives alone, then the higher one starts and takes the base through a zero.
        state["nav2" if loser == "N" else "cmd_vel"] = True
        phase(loser, rf"Z*{loser}+")
        state["nav2" if winner == "N" else "cmd_vel"] = True
        phase(winner, rf"{loser}*Z+{winner}+")
        spin(0.6)
        assert set(output[-25:]) == {winner}
        # Once the higher source goes quiet past twist_timeout_sec, the lower one resumes through a zero.
        state["nav2" if winner == "N" else "cmd_vel"] = False
        phase(loser, rf"{winner}*Z+{loser}+")
        seen = re.sub(r"(.)\1+", r"\1", "".join(output))
        assert "?" not in seen and not re.search(r"[NC][NC]", seen), seen
    finally:
        executor.shutdown()
        node.destroy_node()
        peer.destroy_node()
        rclpy.shutdown()
