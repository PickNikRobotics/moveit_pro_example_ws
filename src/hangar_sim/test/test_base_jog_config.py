#!/usr/bin/env python3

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

"""Guard the base controllers' configuration and command inputs: no simulator, no ROS."""

import ast
import itertools
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
CONTROL = yaml.safe_load(
    (PACKAGE / "config/control/picknik_ur.ros2_control.yaml").read_text()
)
OTHER_BASE_CONTROLLERS = ("platform_velocity_controller_nav2",)
BASE_CONTROLLERS = OTHER_BASE_CONTROLLERS + ("platform_velocity_controller_base_jog",)
# Parameters ros2_controllers' mecanum_drive_controller 4.43.1 declares (src/mecanum_drive_controller.yaml), plus
# use_sim_time. The controller silently ignores any other key, such as the deleted fork's command_timeout.
UPSTREAM_PARAMETERS = frozenset(
    [
        "use_sim_time",
        "reference_timeout",
        "tf_frame_prefix_enable",
        "tf_frame_prefix",
        "base_frame_id",
        "odom_frame_id",
        "enable_odom_tf",
        "twist_covariance_diagonal",
        "pose_covariance_diagonal",
        "kinematics.wheels_radius",
        "kinematics.sum_of_robot_center_projection_on_X_Y_axis",
        "kinematics.base_frame_offset.x",
        "kinematics.base_frame_offset.y",
        "kinematics.base_frame_offset.theta",
    ]
    + [
        f"{wheel}_wheel_{kind}_joint_name"
        for wheel, kind in itertools.product(
            ("front_left", "front_right", "rear_right", "rear_left"),
            ("command", "state"),
        )
    ]
    + [
        f"{axis}.{limit}"
        for axis, limit in itertools.product(
            ("linear.x", "linear.y", "angular.z"),
            (
                "max_velocity",
                "min_velocity",
                "max_acceleration",
                "max_deceleration",
                "max_acceleration_reverse",
                "max_deceleration_reverse",
                "max_jerk",
                "min_jerk",
            ),
        )
    ]
)
WHEEL_PARAMETERS = tuple(
    f"{wheel}_wheel_command_joint_name"
    for wheel in ("front_left", "front_right", "rear_right", "rear_left")
)


def read_yaml(relative_path: str) -> dict:
    """Read a package configuration file."""
    return yaml.safe_load((PACKAGE / relative_path).read_text())


@pytest.fixture
def base_jog() -> dict:
    """Resolve BaseJog through the config entry the Runtime loads."""
    location = read_yaml("config/config.yaml")["moveit_params"]["base_jog"]
    assert location["package"] == "hangar_sim"
    return read_yaml(location["path"])


@pytest.fixture
def controller(base_jog: dict) -> dict:
    """The parameters of the controller the Base tab activates."""
    return CONTROL[base_jog["controller"]]["ros__parameters"]


def test_base_jog_controller_is_dedicated_and_loaded_inactive(base_jog: dict) -> None:
    """The Base tab owns its own controller, which starts inactive."""
    name = base_jog["controller"]
    assert name not in OTHER_BASE_CONTROLLERS
    ros2_control = read_yaml("config/config.yaml")["ros2_control"]
    assert name in ros2_control["controllers_inactive_at_startup"]
    assert name not in ros2_control["controllers_active_at_startup"]
    assert CONTROL["controller_manager"]["ros__parameters"][name]["type"] == (
        "mecanum_drive_controller/MecanumDriveController"
    )


@pytest.mark.parametrize("other", OTHER_BASE_CONTROLLERS)
def test_base_jog_controller_claims_the_same_wheels(
    controller: dict, other: str
) -> None:
    """Shared wheels make activating one base controller deactivate the others."""
    for wheel in WHEEL_PARAMETERS:
        assert controller[wheel] == CONTROL[other]["ros__parameters"][wheel]


@pytest.mark.parametrize("name", BASE_CONTROLLERS)
def test_base_controller_parameters_are_upstream_parameters(name: str) -> None:
    """Every key is one mecanum_drive_controller declares, so none is silently ignored."""
    assert set(CONTROL[name]["ros__parameters"]) <= UPSTREAM_PARAMETERS


@pytest.mark.parametrize("name", BASE_CONTROLLERS)
@pytest.mark.parametrize("axis", ["linear.x", "linear.y", "angular.z"])
def test_base_controller_clamps_velocity(name: str, axis: str) -> None:
    """Unset limits mean no clamp upstream, and the clamp is the only bound on an infinite reference."""
    parameters = CONTROL[name]["ros__parameters"]
    assert 0 < parameters[f"{axis}.max_velocity"] < math.inf
    assert -math.inf < parameters[f"{axis}.min_velocity"] < 0


@pytest.mark.parametrize("name", BASE_CONTROLLERS)
def test_base_controller_and_nav2_share_a_clock(name: str) -> None:
    """The controller accepts future stamps, so wall-time commands to a sim-time controller would never time out."""
    assert CONTROL[name]["ros__parameters"]["use_sim_time"] is False
    for launch_file in (
        "launch/sim/navigation_launch.py",
        "launch/sim/robot_drivers_to_persist_sim.launch.py",
    ):
        tree = ast.parse((PACKAGE / launch_file).read_text())
        defaults = [
            keyword.value.value
            for call in ast.walk(tree)
            if isinstance(call, ast.Call)
            and getattr(call.func, "id", None) == "DeclareLaunchArgument"
            and call.args
            and getattr(call.args[0], "value", None) == "use_sim_time"
            for keyword in call.keywords
            if keyword.arg == "default_value"
        ]
        assert defaults == ["false"], launch_file


@pytest.mark.parametrize("name", BASE_CONTROLLERS)
def test_base_controller_stops_soon_after_the_last_command(name: str) -> None:
    """The reference timeout stops the base when commands stop, including when BaseJog's release never arrives."""
    # 0 would reset the reference after every update, so the base would only move while commands
    # arrive faster than the controller runs.
    assert 0 < CONTROL[name]["ros__parameters"]["reference_timeout"] <= 0.5


@pytest.mark.parametrize("axis", ["linear.x", "linear.y", "angular.z"])
def test_base_jog_controller_ramps_symmetrically(controller: dict, axis: str) -> None:
    """BaseJog sends steps, so the controller must ramp them the same way in both directions."""
    maximum = controller[f"{axis}.max_acceleration"]
    assert maximum > 0
    # Unset, the deceleration and reverse limits mirror max_acceleration.
    for mirrored in (
        "max_deceleration",
        "max_acceleration_reverse",
        "max_deceleration_reverse",
    ):
        assert f"{axis}.{mirrored}" not in controller


@pytest.mark.parametrize(
    ("limit", "axis"),
    [("max_linear_velocity", "linear.x"), ("max_angular_velocity", "angular.z")],
)
def test_base_jog_speed_caps_fit_controller(
    base_jog: dict, controller: dict, limit: str, axis: str
) -> None:
    """Both command directions stay within the controller's limits."""
    speed = base_jog[limit]
    assert math.isfinite(speed)
    assert speed > 0
    assert speed <= controller[f"{axis}.max_velocity"]
    assert -speed >= controller[f"{axis}.min_velocity"]


def test_base_jog_names_the_mobile_base(base_jog: dict) -> None:
    """The Base tab jogs the SRDF's mobile base, the only base the robot has."""
    srdf = ET.parse(PACKAGE / "config/moveit/picknik_ur.srdf")
    assert [base.attrib["name"] for base in srdf.findall("mobile_base")] == [
        base_jog["planning_group"]
    ]


def test_base_mode_switches_controller_before_jogging(base_jog: dict) -> None:
    """Mode 8 waits for any one-shot command to finish, activates the selected controller, then publishes to its own input."""
    tree = ET.parse(PACKAGE / "objectives/request_teleoperation.xml")
    branch = tree.find(".//Control[@_while='teleop_mode == 8']")
    assert branch is not None
    (gate,) = list(branch)
    assert gate.attrib["_while"] == "teleoperation_command_active == false"
    switch, jog = list(gate)
    assert switch.attrib["ID"] == "SwitchController"
    assert switch.attrib["activate_controllers"] == "{controllers}"
    assert jog.attrib["ID"] == "BaseJog"
    assert jog.attrib["cmd_vel_topic"] == f"/{base_jog['controller']}/reference"


@pytest.mark.parametrize(
    "node", ["controller_server", "behavior_server", "velocity_smoother"]
)
def test_nav2_publishes_stamped_commands(node: str) -> None:
    """mecanum_drive_controller only accepts TwistStamped, so every Nav2 velocity publisher must stamp."""
    assert (
        read_yaml("params/nav2_params.yaml")[node]["ros__parameters"][
            "enable_stamped_cmd_vel"
        ]
        is True
    )


def test_velocity_smoother_keeps_stamps_fresh() -> None:
    """A repeated input stamp ages past reference_timeout, and the controller stops the base."""
    smoother = read_yaml("params/nav2_params.yaml")["velocity_smoother"][
        "ros__parameters"
    ]
    assert smoother["stamp_smoothed_velocity_with_smoothing_time"] is True


def composable_node_remaps(relative_path: str) -> dict:
    """Map each ComposableNode name in a launch file to the string pairs in its remappings."""
    tree = ast.parse((PACKAGE / relative_path).read_text())
    remaps = {}
    for call in ast.walk(tree):
        if not (
            isinstance(call, ast.Call)
            and getattr(call.func, "id", None) == "ComposableNode"
        ):
            continue
        keywords = {keyword.arg: keyword.value for keyword in call.keywords}
        remaps[keywords["name"].value] = {
            (pair.elts[0].value, pair.elts[1].value)
            for pair in ast.walk(keywords.get("remappings", ast.List(elts=[])))
            if isinstance(pair, ast.Tuple)
            and all(isinstance(element, ast.Constant) for element in pair.elts)
        }
    return remaps


def test_nav2_commands_reach_the_nav2_controller_reference() -> None:
    """The behavior server and velocity smoother publish to the controller's only command input."""
    remaps = composable_node_remaps("launch/sim/navigation_launch.py")
    reference = "platform_velocity_controller_nav2/reference"
    assert ("cmd_vel", reference) in remaps["behavior_server"]
    assert ("cmd_vel_smoothed", reference) in remaps["velocity_smoother"]
    assert ("cmd_vel", "cmd_vel_nav") in remaps["controller_server"]
    launch = (PACKAGE / "launch/sim/navigation_launch.py").read_text()
    assert "cmd_vel_unstamped" not in launch
    assert read_yaml("config/frontend_settings.yaml")["nav2CmdVelTopic"] == (
        "/platform_velocity_controller_nav2/reference"
    )
