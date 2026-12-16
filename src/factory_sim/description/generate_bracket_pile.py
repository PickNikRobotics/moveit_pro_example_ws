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

"""Offline, seedable generator for the bracket pile in factory_sim's left bin.

Not run at simulation time. Run it after changing the bracket count or the bracket
geometry, and commit its outputs:
  - brackets_generated.xml               one body per bracket, from bracket_collision_geometry.xml
  - bracket_welds_generated.xml          one inactive suction weld per bracket
  - bracket_pile_keyframes_generated.xml keyframe "default" plus pile_0..pile_3

Each pile drops the brackets from random poses into the near half of the bin, where the arm
can plan the vacuum pick, simulates until they come to rest, and stores the result, so a reset
loads a pile that is already settled. "default" is pile_0. Brackets are explicit bodies rather than <replicate>, which corrupts keyframe qpos
(see the comment in scene.xml).

The scene includes the robot model from picknik_accessories at install time, so pass that
directory. MuJoCo's Python bindings ship in the MoveIt Pro image:

  docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$PWD/src:/src" -w /src \
    --entrypoint python3 picknikciuser/moveit-pro:main-jazzy \
    factory_sim/description/generate_bracket_pile.py \
    --accessories picknik_accessories/mujoco_assets \\
    --fanuc-meshes external_dependencies/fanuc/fanuc_lrmate200id_support/meshes
"""

import argparse
import math
import shutil
import tempfile
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent

# Left bin interior in world coordinates (scene.xml: bin_table, left_bin and its walls).
BIN_X = (-0.4155, -0.0845)
BIN_Y = (0.3202, 0.8798)
BIN_FLOOR_Z = 0.2525
BIN_TOP_Z = 0.418

# qpos of the non-bracket free bodies and the robot in every keyframe, as scene.xml had them.
ROBOT_QPOS = [0.0] * 6
OTHER_FREE_BODY_QPOS = {
    "shelf": [0.25, -0.4, 0.2301, 1, 0, 0, 0],
    "gripper_base": [0.25, 0.08, 0.3, 0, 1, 0, 0],
    "inspection_tool_base": [0.25, -0.08, 0.3, 0, 1, 0, 0],
}

# Brackets must lie face up enough for a top-down suction approach: the angle between the
# bracket's z axis and world z stays under this limit. A flipped bracket has no approach.
MAX_TILT_RAD = math.radians(60.0)
MAX_SETTLE_SECONDS = 20.0
REST_HOLD_SECONDS = 0.5  # every bracket must stay at rest this long
REST_SPEED = 0.005  # m/s and rad/s: every bracket slower than this counts as at rest.
# Reset Left Bin to a Random Bracket Pile chooses among exactly this many piles.
PILE_COUNT = 4
EDGE_MARGIN = 0.07  # m between a sampled bracket center and a bin wall.

# Vacuum Pick Bracket Part Subtree's pick point, in the bracket body frame.
PICK_OFFSET = np.array([0.164, -0.080, 0.01])
# The arm plans the vacuum pick only for pick points this close to the robot: a planning sweep
# on the bin floor found every approach yaw planned up to y = 0.60 m and none from 0.70 m, and
# the far corner by the -x wall failed at 0.60 m. Brackets are dropped and kept only there.
REACH_MAX_Y = 0.58
FAR_CORNER_X = -0.32  # with y above FAR_CORNER_Y, the wrist meets the -x bin rim
FAR_CORNER_Y = 0.54
DROP_MAX_Y = 0.52  # sampled bracket centers stay this near, so settled pick points rarely pass REACH_MAX_Y


def bracket_name(index):
    return f"bracket-0-{index}"


def brackets_xml(count):
    template = (HERE / "bracket_collision_geometry.xml").read_text()
    start = template.index('  <body name="bracket">')
    end = template.index("  </body>", start) + len("  </body>")
    body = template[start:end]
    bodies = []
    for i in range(count):
        # Every body starts at the origin; the keyframes place them.
        bodies.append(
            body.replace(
                '<body name="bracket">', f'<body name="{bracket_name(i)}">'
            ).replace(
                '<site name="bracket_part_pose" />',
                f'<site name="bracket_part_pose-0-{i}" />',
            )
        )
    return (
        "<!-- Generated by generate_bracket_pile.py from bracket_collision_geometry.xml. -->\n"
        '<mujoco model="brackets_generated">\n' + "\n".join(bodies) + "\n</mujoco>\n"
    )


def welds_xml(count):
    welds = "".join(
        f"""    <weld
      name="suction_cup_{bracket_name(i)}"
      body1="{bracket_name(i)}"
      body2="suction_tool_tip"
      active="false"
      torquescale="5"
    />
"""
        for i in range(count)
    )
    return (
        "<!-- Generated by generate_bracket_pile.py. MujocoSystem activates the weld of a bracket\n"
        "     only while that bracket touches the suction cup tip and the cup is on. -->\n"
        '<mujoco model="bracket_welds_generated">\n  <equality>\n'
        + welds
        + "  </equality>\n</mujoco>\n"
    )


def format_qpos(values):
    return " ".join(f"{v:.6g}" for v in values)


def keyframes_xml(keys, nu):
    entries = "".join(
        f"""    <key
      name="{name}"
      qpos="{format_qpos(qpos)}"
      ctrl="{format_qpos([0.0] * nu)}"
    />
"""
        for name, qpos in keys
    )
    return (
        "<!-- Generated by generate_bracket_pile.py: each pile is the left bin's brackets after they\n"
        '     settled from random drop poses. "default" is pile_0. -->\n'
        '<mujoco model="bracket_pile_keyframes_generated">\n  <keyframe>\n'
        + entries
        + "  </keyframe>\n</mujoco>\n"
    )


def free_qpos_address(model, body):
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    if body_id < 0:
        raise RuntimeError(f"Body '{body}' is not in the model.")
    return model.jnt_qposadr[model.body_jntadr[body_id]]


def free_dof_address(model, body):
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    return model.jnt_dofadr[model.body_jntadr[body_id]]


def base_qpos(model, count, bracket_qpos):
    """qpos with the robot and the other free bodies at their scene.xml values."""
    qpos = np.zeros(model.nq)
    qpos[: len(ROBOT_QPOS)] = ROBOT_QPOS
    for body, values in OTHER_FREE_BODY_QPOS.items():
        adr = free_qpos_address(model, body)
        qpos[adr : adr + 7] = values
    for i in range(count):
        adr = free_qpos_address(model, bracket_name(i))
        qpos[adr : adr + 7] = bracket_qpos[i]
    return qpos


def bracket_center_offset(model):
    """Center of a bracket's collision boxes in its body frame; the body origin is at a corner."""
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, bracket_name(0))
    geoms = [
        g
        for g in range(model.ngeom)
        if model.geom_bodyid[g] == body_id and model.geom_contype[g]
    ]
    return np.mean([model.geom_pos[g] for g in geoms], axis=0)


def yaw_tilt_quat(yaw, roll, pitch):
    quat = np.zeros(4)
    mujoco.mju_euler2Quat(quat, np.array([roll, pitch, yaw]), "xyz")
    return quat


def tilt_angle(quat):
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, quat)
    return math.acos(max(-1.0, min(1.0, rot[8])))


def sample_drop(rng, count, offset):
    poses = []
    for i in range(count):
        quat = yaw_tilt_quat(
            rng.uniform(-math.pi, math.pi),
            rng.uniform(-0.3, 0.3),
            rng.uniform(-0.3, 0.3),
        )
        center = np.array(
            [
                rng.uniform(BIN_X[0] + EDGE_MARGIN, BIN_X[1] - EDGE_MARGIN),
                rng.uniform(BIN_Y[0] + EDGE_MARGIN, DROP_MAX_Y),
                BIN_FLOOR_Z + 0.05 + 0.045 * i,
            ]
        )
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, quat)
        origin = center - rot.reshape(3, 3) @ offset
        poses.append([*origin, *quat])
    return poses


def max_bracket_speed(model, data, count):
    return max(
        np.max(np.abs(data.qvel[free_dof_address(model, bracket_name(i)) :][:6]))
        for i in range(count)
    )


def settle_until_at_rest(model, data, count):
    """Step until every bracket has stayed at rest for REST_HOLD_SECONDS; False on timeout."""
    hold_steps = int(REST_HOLD_SECONDS / model.opt.timestep)
    still = 0
    for _ in range(int(MAX_SETTLE_SECONDS / model.opt.timestep)):
        mujoco.mj_step(model, data)
        still = still + 1 if max_bracket_speed(model, data, count) < REST_SPEED else 0
        if still >= hold_steps:
            return True
    return False


def pick_point(body):
    return body.xpos + body.xmat.reshape(3, 3) @ PICK_OFFSET


def reachable(point):
    return point[1] <= REACH_MAX_Y and not (
        point[0] < FAR_CORNER_X and point[1] > FAR_CORNER_Y
    )


def settled_pile(model, count, rng, offset):
    """Drop brackets until a drop settles with every bracket in the bin, face up, at rest and in reach."""
    data = mujoco.MjData(model)
    for attempt in range(200):
        mujoco.mj_resetData(model, data)
        data.qpos[:] = base_qpos(model, count, sample_drop(rng, count, offset))
        data.ctrl[:] = 0.0
        if not settle_until_at_rest(model, data, count):
            continue
        pile = []
        for i in range(count):
            adr = free_qpos_address(model, bracket_name(i))
            dof = free_dof_address(model, bracket_name(i))
            qpos = data.qpos[adr : adr + 7].copy()
            site = data.site(f"bracket_part_pose-0-{i}")
            body = data.body(bracket_name(i))
            center = body.xpos + body.xmat.reshape(3, 3) @ offset
            inside = (
                BIN_X[0] < center[0] < BIN_X[1]
                and BIN_Y[0] < center[1] < BIN_Y[1]
                and center[2] < BIN_TOP_Z
            )
            at_rest = np.max(np.abs(data.qvel[dof : dof + 6])) < REST_SPEED
            if (
                not (
                    inside
                    and at_rest
                    and tilt_angle(qpos[3:]) < MAX_TILT_RAD
                    and reachable(pick_point(body))
                )
                or site.xpos[2] < BIN_FLOOR_Z - 0.01
            ):
                break
            qpos[3:] /= np.linalg.norm(qpos[3:])
            pile.append(qpos)
        else:
            return pile, attempt + 1
    raise RuntimeError(
        "No drop settled with every bracket face up and in reach after 200 attempts."
    )


def load_model(accessories, fanuc_meshes, generated=None):
    """Stage the description the way the factory_sim and picknik_accessories installs lay it out.

    `generated` maps file names to contents that replace the committed generated files in the
    staging copy only.
    """
    with tempfile.TemporaryDirectory() as staging:
        staging = Path(staging)
        shutil.copytree(HERE, staging, dirs_exist_ok=True)
        for name, text in (generated or {}).items():
            (staging / name).write_text(text)
        shutil.copytree(accessories, staging, dirs_exist_ok=True)
        # The install puts the Fanuc meshes beside scene.xml; MuJoCo's Python bindings resolve
        # mesh paths relative to the including file, lrmate200id/, so stage both.
        shutil.copytree(fanuc_meshes, staging / "meshes", dirs_exist_ok=True)
        shutil.copytree(
            fanuc_meshes, staging / "lrmate200id" / "meshes", dirs_exist_ok=True
        )
        return mujoco.MjModel.from_xml_path(str(staging / "scene.xml"))


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--accessories",
        type=Path,
        required=True,
        help="picknik_accessories/mujoco_assets",
    )
    parser.add_argument(
        "--fanuc-meshes",
        type=Path,
        required=True,
        help="fanuc_lrmate200id_support/meshes",
    )
    parser.add_argument(
        "--count", type=int, default=8, help="number of brackets in the left bin"
    )
    parser.add_argument("--seed", type=int, default=24225)
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count must be positive")

    generated = {
        "brackets_generated.xml": brackets_xml(args.count),
        "bracket_welds_generated.xml": welds_xml(args.count),
        # The settling runs load the scene without keyframes; the committed ones may not fit.
        "bracket_pile_keyframes_generated.xml": '<mujoco model="bracket_pile_keyframes_generated">\n'
        "  <keyframe />\n</mujoco>\n",
    }
    model = load_model(args.accessories, args.fanuc_meshes, generated)
    offset = bracket_center_offset(model)
    rng = np.random.default_rng(args.seed)
    keys = []
    for k in range(PILE_COUNT):
        pile, attempts = settled_pile(model, args.count, rng, offset)
        keys.append((f"pile_{k}", base_qpos(model, args.count, pile)))
        print(f"pile_{k}: settled on attempt {attempts}")
    generated["bracket_pile_keyframes_generated.xml"] = keyframes_xml(
        [("default", keys[0][1]), *keys], model.nu
    )
    # Write only once every pile settled, so a failed run leaves the committed files intact.
    for name, text in generated.items():
        (HERE / name).write_text(text)


if __name__ == "__main__":
    main()
