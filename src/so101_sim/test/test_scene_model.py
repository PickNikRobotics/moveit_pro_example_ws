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
"""Check the MuJoCo bench against the robot description and its own Objectives."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import pytest
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory

SHARE = Path(get_package_share_directory("so101_sim"))
JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]
CUBE_HALF = 0.015


@pytest.fixture(scope="module")
def model():
    return mujoco.MjModel.from_xml_path(str(SHARE / "description/scene.xml"))


@pytest.fixture
def data(model):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("default").id)
    mujoco.mj_forward(model, data)
    return data


@pytest.fixture(scope="module")
def urdf():
    return ET.fromstring(
        xacro.process_file(str(SHARE / "description/so101.urdf.xacro")).toxml()
    )


@pytest.fixture(scope="module")
def waypoints():
    entries = yaml.safe_load((SHARE / "waypoints/so101_waypoints.yaml").read_text())
    return {
        entry["name"]: dict(
            zip(entry["joint_state"]["name"], entry["joint_state"]["position"])
        )
        for entry in entries
    }


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def axis_angle_matrix(axis, angle):
    x, y, z = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * skew @ skew


def urdf_link_poses(urdf, positions):
    """World pose (position, rotation) of every URDF link at the given joint positions."""
    poses = {"world": (np.zeros(3), np.eye(3))}
    joints = list(urdf.iter("joint"))
    while len(poses) <= len(joints):
        for joint in joints:
            parent, child = joint.find("parent").get("link"), joint.find("child").get(
                "link"
            )
            if parent not in poses or child in poses:
                continue
            origin = joint.find("origin")
            offset = np.array([float(v) for v in origin.get("xyz", "0 0 0").split()])
            rotation = rpy_matrix(
                *[float(v) for v in origin.get("rpy", "0 0 0").split()]
            )
            if joint.get("type") == "revolute":
                axis = [float(v) for v in joint.find("axis").get("xyz").split()]
                rotation = rotation @ axis_angle_matrix(
                    axis, positions[joint.get("name")]
                )
            parent_position, parent_rotation = poses[parent]
            poses[child] = (
                parent_position + parent_rotation @ offset,
                parent_rotation @ rotation,
            )
    return poses


def set_arm(model, data, positions):
    for name, value in positions.items():
        data.qpos[model.joint(name).qposadr[0]] = value
    mujoco.mj_forward(model, data)


def test_keyframe_matches_model_dof_count(model):
    key = ET.parse(SHARE / "description/scene.xml").find(
        "keyframe/key[@name='default']"
    )
    assert len(key.get("qpos").split()) == model.nq
    assert len(key.get("ctrl").split()) == model.nu


def test_one_position_actuator_per_urdf_joint(model, urdf):
    limits = {
        joint.get("name"): joint.find("limit")
        for joint in urdf.iter("joint")
        if joint.get("type") == "revolute"
    }
    assert sorted(limits) == sorted(JOINTS)
    assert [model.actuator(i).name for i in range(model.nu)] == JOINTS
    for i, name in enumerate(JOINTS):
        actuator = model.actuator(i)
        assert model.joint(actuator.trnid[0]).name == name
        assert (
            actuator.gainprm[0] > 0 and actuator.biasprm[1] == -actuator.gainprm[0]
        ), name
        expected = [float(limits[name].get("lower")), float(limits[name].get("upper"))]
        np.testing.assert_allclose(
            actuator.ctrlrange, expected, atol=1e-4, err_msg=name
        )
        np.testing.assert_allclose(
            model.joint(name).range, expected, atol=1e-4, err_msg=name
        )


@pytest.mark.parametrize(
    "positions",
    [
        dict.fromkeys(JOINTS, 0.0),
        dict(zip(JOINTS, [0.0, -0.5, 0.6, 1.3, 0.0, 0.0])),
        dict(zip(JOINTS, [1.2, 1.0, -1.1, -0.9, 2.0, 1.5])),
        dict(zip(JOINTS, [-1.5, -1.4, 1.5, 1.4, -2.5, -0.1])),
    ],
)
def test_bodies_sit_where_the_urdf_places_their_links(model, data, urdf, positions):
    set_arm(model, data, positions)
    poses = urdf_link_poses(urdf, positions)
    bodies = [
        model.body(i).name for i in range(1, model.nbody) if model.body(i).name in poses
    ]
    assert {"bench", "base_link", "gripper_link", "moving_jaw_so101_v1_link"} <= set(
        bodies
    )
    for name in bodies:
        position, rotation = poses[name]
        np.testing.assert_allclose(
            data.body(name).xpos, position, atol=1e-5, err_msg=name
        )
        np.testing.assert_allclose(
            data.body(name).xmat.reshape(3, 3), rotation, atol=1e-4, err_msg=name
        )


def test_jaw_contacts_are_convex_collision_geometry(model):
    collision_meshes = {
        "wrist_roll_follower_so101_gripper_part0_v1",
        "moving_jaw_so101_gripper_part0_v1",
        "moving_jaw_so101_gripper_part1_v1",
    }
    jaw_bodies = {
        model.body("gripper_link").id,
        model.body("moving_jaw_so101_v1_link").id,
    }
    jaw_contacts = 0
    for i in range(model.ngeom):
        geom = model.geom(i)
        colliding = geom.contype[0] or geom.conaffinity[0]
        is_mesh = geom.type[0] == mujoco.mjtGeom.mjGEOM_MESH
        mesh = model.mesh(geom.dataid[0]).name if is_mesh else None
        if is_mesh and mesh not in collision_meshes:
            # Visual meshes never collide; MuJoCo would use their convex hull.
            assert not colliding, mesh
        if colliding and geom.bodyid[0] in jaw_bodies:
            jaw_contacts += 1
    assert jaw_contacts >= 20


def test_every_camera_has_an_optical_frame_and_the_shared_resolution(model, data):
    for i in range(model.ncam):
        camera = model.camera(i)
        np.testing.assert_array_equal(
            model.cam_resolution[i],
            [model.vis.global_.offwidth, model.vis.global_.offheight],
        )
        site = data.site(f"{camera.name}_optical_frame")
        np.testing.assert_allclose(site.xpos, data.camera(camera.name).xpos, atol=1e-6)
        flip = np.diag([1.0, -1.0, -1.0])
        np.testing.assert_allclose(
            site.xmat.reshape(3, 3),
            data.camera(camera.name).xmat.reshape(3, 3) @ flip,
            atol=1e-3,
        )


def test_servos_hold_the_keyframe_and_the_cubes_rest_on_the_bench(model, data):
    mujoco.mj_step(model, data, nstep=int(2.0 / model.opt.timestep))
    for name in JOINTS:
        assert data.joint(name).qpos[0] == pytest.approx(
            data.ctrl[model.actuator(name).id], abs=0.02
        ), name
    for cube in ("red_cube", "blue_cube"):
        assert data.body(cube).xpos[2] == pytest.approx(CUBE_HALF, abs=1e-3), cube


def stack_objective_steps():
    """The arm and gripper targets the Stack Red Cube on Blue Cube Objective moves through, in order."""
    tree = (
        ET.parse(SHARE / "objectives/stack_red_cube_on_blue_cube.xml")
        .getroot()
        .find("BehaviorTree")
    )
    steps = []
    for subtree in tree.find("Control"):
        subtree_id = subtree.get("ID")
        if subtree_id == "Reset MuJoCo Sim":
            steps.append(("reset", None))
        elif subtree_id in ("Close Gripper", "Open Gripper"):
            steps.append(
                (
                    "gripper",
                    (
                        "Gripper Closed"
                        if subtree_id == "Close Gripper"
                        else "Gripper Open"
                    ),
                )
            )
        else:
            assert subtree_id == "Move to Named Waypoint"
            steps.append(
                (subtree.get("joint_group_name"), subtree.get("waypoint_name"))
            )
    return steps


def test_stack_objective_waypoints_stack_the_red_cube_in_physics(
    model, data, waypoints
):
    def move(targets, duration=1.5, settle=0.5):
        start = data.ctrl.copy()
        goal = start.copy()
        for name, value in targets.items():
            goal[model.actuator(name).id] = value
        steps = int(duration / model.opt.timestep)
        for step in range(1, steps + 1):
            s = step / steps
            data.ctrl[:] = start + (3 * s * s - 2 * s * s * s) * (goal - start)
            mujoco.mj_step(model, data)
        mujoco.mj_step(model, data, nstep=int(settle / model.opt.timestep))

    highest = 0.0
    for group, waypoint in stack_objective_steps():
        if group == "reset":
            mujoco.mj_resetDataKeyframe(model, data, model.key("default").id)
            continue
        joints = ["gripper"] if group == "gripper" else JOINTS[:5]
        move({name: waypoints[waypoint][name] for name in joints})
        highest = max(highest, data.body("red_cube").xpos[2])

    red, blue = data.body("red_cube").xpos, data.body("blue_cube").xpos
    assert highest > 0.06, "the red cube was never lifted"
    np.testing.assert_allclose(red[:2], blue[:2], atol=0.005)
    assert red[2] - blue[2] == pytest.approx(2 * CUBE_HALF, abs=0.002)
    assert blue[2] == pytest.approx(CUBE_HALF, abs=1e-3)
