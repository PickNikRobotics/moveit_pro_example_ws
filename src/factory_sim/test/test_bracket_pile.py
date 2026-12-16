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
"""Check the generated bracket pile: bodies, suction welds, and the settled pile keyframes."""
import importlib.util
import math
from pathlib import Path

import mujoco
import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory

DESCRIPTION = Path(get_package_share_directory("factory_sim")) / "description"
SPEC = importlib.util.spec_from_file_location(
    "generate_bracket_pile", DESCRIPTION / "generate_bracket_pile.py"
)
pile = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(pile)

PILE_KEYS = ["pile_0", "pile_1", "pile_2", "pile_3"]


@pytest.fixture(scope="module")
def model():
    return pile.load_model(
        Path(get_package_share_directory("picknik_accessories")) / "mujoco_assets",
        Path(get_package_share_directory("fanuc_lrmate200id_support")) / "meshes",
    )


@pytest.fixture(scope="module")
def brackets(model):
    names = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b)
        for b in range(model.nbody)
    ]
    return [n for n in names if n and n.startswith("bracket-0-")]


def body_id(model, name):
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)


def key_id(model, name):
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, name)
    assert key >= 0, f"keyframe {name} is missing"
    return key


def bracket_centers(model, data, brackets, offset):
    return np.array(
        [data.body(b).xpos + data.body(b).xmat.reshape(3, 3) @ offset for b in brackets]
    )


def contact_bodies(model, data, body):
    """Bodies in MuJoCo's contact list with `body`, as MujocoSystem collects them for a suction cup."""
    touching = set()
    for c in data.contact[: data.ncon]:
        pair = (model.geom_bodyid[c.geom[0]], model.geom_bodyid[c.geom[1]])
        if body in pair:
            touching.add(pair[1] if pair[0] == body else pair[0])
    return touching


def test_every_bracket_has_one_suction_weld(model, brackets):
    assert len(brackets) == 8
    tip = body_id(model, "suction_tool_tip")
    for name in brackets:
        welds = [
            e
            for e in range(model.neq)
            if model.eq_type[e] == mujoco.mjtEq.mjEQ_WELD
            and body_id(model, name) in (model.eq_obj1id[e], model.eq_obj2id[e])
        ]
        assert len(welds) == 1, name
        assert tip in (model.eq_obj1id[welds[0]], model.eq_obj2id[welds[0]]), name
        assert not model.eq_active0[welds[0]], f"{name}'s weld starts active"


def test_default_keyframe_is_pile_0(model):
    np.testing.assert_array_equal(
        model.key_qpos[key_id(model, "default")],
        model.key_qpos[key_id(model, "pile_0")],
    )


@pytest.mark.parametrize("key", PILE_KEYS)
def test_pile_is_settled_face_up_and_in_reach(model, brackets, key):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, key_id(model, key))
    mujoco.mj_forward(model, data)
    offset = pile.bracket_center_offset(model)
    before = bracket_centers(model, data, brackets, offset)
    for name, center in zip(brackets, before):
        assert pile.BIN_X[0] < center[0] < pile.BIN_X[1], name
        assert pile.BIN_Y[0] < center[1] < pile.BIN_Y[1], name
        assert pile.BIN_FLOOR_Z < center[2] < pile.BIN_TOP_Z, name
        assert pile.tilt_angle(data.body(name).xquat) < pile.MAX_TILT_RAD, name
        assert pile.reachable(
            pile.pick_point(data.body(name))
        ), f"{name}'s pick point is out of reach"
    # A reset must load a pile that stays put; one that slides would move under the camera.
    for _ in range(int(1.0 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    moved = np.linalg.norm(
        bracket_centers(model, data, brackets, offset) - before, axis=1
    )
    assert moved.max() < 0.005, dict(zip(brackets, moved.round(4)))


@pytest.mark.parametrize("key", PILE_KEYS)
def test_suction_cup_touches_only_the_bracket_under_it(model, brackets, key):
    """MujocoSystem welds every bracket in the cup tip's contact list, so the list must hold only the
    bracket the cup is pressed on, not the brackets that bracket rests on or touches."""
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, key_id(model, key))
    mujoco.mj_forward(model, data)
    touching_pairs = {
        name: contact_bodies(model, data, body_id(model, name))
        & {body_id(model, b) for b in brackets}
        for name in brackets
    }
    stacked = [n for n in brackets if touching_pairs[n]]
    assert stacked, f"no two brackets touch in {key}"
    top = max(stacked, key=lambda n: data.body(n).xpos[2])

    # Press the cup face 1 mm into the top face of the top bracket's largest collision box.
    top_id = body_id(model, top)
    boxes = [
        g
        for g in range(model.ngeom)
        if model.geom_bodyid[g] == top_id and model.geom_contype[g]
    ]
    box = max(boxes, key=lambda g: model.geom_size[g][0] * model.geom_size[g][1])
    normal = data.geom_xmat[box].reshape(3, 3)[:, 2]
    if normal[2] < 0:
        normal = -normal
    face = data.geom_xpos[box] + normal * model.geom_size[box][2]
    tip_half_height = 0.005
    tip_center = face + normal * (tip_half_height - 0.001)
    quat = np.zeros(4)
    mujoco.mju_quatZ2Vec(quat, -normal)
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, quat)
    tip_in_base = np.array([0.0, 0.0, 0.04 + 0.055])
    adr = model.jnt_qposadr[model.body_jntadr[body_id(model, "gripper_base")]]
    data.qpos[adr : adr + 3] = tip_center - rot.reshape(3, 3) @ tip_in_base
    data.qpos[adr + 3 : adr + 7] = quat
    mujoco.mj_forward(model, data)

    tip_contacts = contact_bodies(model, data, body_id(model, "suction_tool_tip"))
    bracket_contacts = {
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b) for b in tip_contacts
    } & set(brackets)
    assert math.isclose(
        np.linalg.norm(data.body("suction_tool_tip").xpos - tip_center),
        0.0,
        abs_tol=1e-6,
    )
    assert bracket_contacts == {
        top
    }, f"{key}: cup on {top} touches {sorted(bracket_contacts)}"
