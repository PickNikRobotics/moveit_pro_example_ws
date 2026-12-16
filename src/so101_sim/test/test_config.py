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
"""Check that so101_sim stands alone and a build of it needs no hardware driver.

The merged config comes from `load_system_config`, the loader `moveit_pro run`
uses; the build closure is walked over the workspace's package manifests, the
same graph `colcon build --packages-up-to so101_sim` and `rosdep install`
resolve.
"""

import os
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from catkin_pkg.packages import find_packages
from moveit_studio_utils_py.system_config import load_system_config

SHARE = Path(get_package_share_directory("so101_sim"))
USER_WS = Path(os.environ["USER_WS"])
DEPENDENCY_TYPES = (
    "buildtool_depends",
    "build_depends",
    "build_export_depends",
    "exec_depends",
    "test_depends",
)


@pytest.fixture(scope="module")
def loaded():
    return load_system_config("so101_sim", USER_WS)


@pytest.fixture(scope="module")
def config(loaded):
    return loaded[0]


@pytest.fixture(scope="module")
def waypoint_names():
    return {
        waypoint["name"]
        for waypoint in yaml.safe_load(
            (SHARE / "waypoints/so101_waypoints.yaml").read_text()
        )
    }


def build_closure(root):
    """Return the workspace packages and the external rosdep keys a build of root reaches."""
    workspace = {
        package.name: package
        for package in find_packages(str(USER_WS / "src")).values()
    }
    packages, keys, pending = set(), set(), [root]
    while pending:
        name = pending.pop()
        if name in packages:
            continue
        packages.add(name)
        package = workspace[name]
        package.evaluate_conditions(os.environ)
        for dependency_type in DEPENDENCY_TYPES:
            for dependency in getattr(package, dependency_type):
                if not dependency.evaluated_condition:
                    continue
                if dependency.name in workspace:
                    pending.append(dependency.name)
                else:
                    keys.add(dependency.name)
    return packages, keys


def test_config_has_no_parent(loaded):
    assert loaded[2] == ["so101_sim"]


def test_every_file_the_config_names_is_local(config):
    description = config.hardware.robot_description
    assert description.urdf.package == "so101_sim"
    assert description.srdf.package == "so101_sim"
    assert config.runtime_launch_file.package == "so101_sim"
    assert config.objectives.waypoints_file.package_name == "so101_sim"
    assert Path(config.waypoints_file_path).is_file()


def test_the_only_hardware_plugin_is_mujoco():
    urdf = ET.fromstring(
        xacro.process_file(str(SHARE / "description/so101.urdf.xacro")).toxml()
    )
    plugins = [plugin.text for plugin in urdf.iter("plugin")]
    assert plugins == ["picknik_mujoco_ros/MujocoSystem"]


def test_simulation_build_pulls_no_hardware_driver():
    packages, keys = build_closure("so101_sim")
    reached = sorted(
        name
        for name in packages | keys
        if "feetech" in name or "so101_base_config" in name
    )
    assert reached == []
    # The vendored driver and the base config are gone from the workspace too.
    assert not (USER_WS / "src/external_dependencies/feetech_ros2_driver").exists()
    assert not (USER_WS / "src/so101_base_config").exists()


def test_objectives_are_saved_in_this_package(config):
    libraries = config.objectives.objective_library_paths
    assert list(libraries)[-1] == "so101_sim_objectives"
    assert libraries["so101_sim_objectives"].package_name == "so101_sim"
    for library in libraries.values():
        assert library.share_path.is_dir()


def test_every_objective_declares_ci_metadata():
    for path in sorted((SHARE / "objectives").glob("*.xml")):
        metadata = {
            key: value
            for field in ET.parse(path).getroot().iter("Metadata")
            for key, value in field.attrib.items()
        }
        assert {"runnable", "subcategory"} <= metadata.keys(), path.name


def test_teleoperation_finds_gripper_objectives():
    ids = {
        tree.get("ID")
        for path in (SHARE / "objectives").glob("*.xml")
        for tree in ET.parse(path).getroot().iter("BehaviorTree")
    }
    assert {"Close Gripper", "Open Gripper"} <= ids


def test_every_named_waypoint_exists(waypoint_names):
    named = {
        subtree.get("waypoint_name")
        for path in (SHARE / "objectives").glob("*.xml")
        for subtree in ET.parse(path).getroot().iter("SubTree")
        if subtree.get("waypoint_name")
        and not subtree.get("waypoint_name").startswith("{")
    }
    assert named
    assert named <= waypoint_names


def test_controllers_cover_every_joint(config):
    ros2_control = config.ros2_control
    control = yaml.safe_load((SHARE / ros2_control["config"]["path"]).read_text())
    joints = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
        "gripper",
    ]
    trajectory = control["joint_trajectory_controller"]["ros__parameters"]
    assert trajectory["joints"] == joints
    assert trajectory["allow_partial_joints_goal"] is True
    assert control["joint_state_broadcaster"]["ros__parameters"]["joints"] == joints
    managed = set(ros2_control["controllers_active_at_startup"]) | set(
        ros2_control["controllers_inactive_at_startup"]
    )
    declared = set(control["controller_manager"]["ros__parameters"]) - {"update_rate"}
    assert managed == declared


def test_srdf_names_only_urdf_links():
    urdf = ET.fromstring(
        xacro.process_file(str(SHARE / "description/so101.urdf.xacro")).toxml()
    )
    links = {link.get("name") for link in urdf.iter("link")}
    srdf = ET.parse(SHARE / "config/moveit/so101.srdf").getroot()
    named = {
        pair.get(key)
        for pair in srdf.iter("disable_collisions")
        for key in ("link1", "link2")
    }
    named |= {link.get("name") for link in srdf.iter("link")}
    named |= {
        chain.get(key)
        for chain in srdf.iter("chain")
        for key in ("base_link", "tip_link")
    }
    named |= {effector.get("parent_link") for effector in srdf.iter("end_effector")}
    assert None not in named
    assert named <= links
