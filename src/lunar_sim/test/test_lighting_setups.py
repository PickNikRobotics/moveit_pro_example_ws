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

"""Each lighting setup loads by keyframe name and its drive shows the condition it is named for.

The drives are checked by posing the base along them in a compiled model and rendering
`oakd_color` offscreen, not by running the simulator, so they stay fast and need no ROS. Shadows
are checked against lighting_ground_truth.py's ray-cast regions, which is also what makes those
regions usable as ground truth for the lighting-hazard input.
"""

import ast
import math
import sys
from pathlib import Path

import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest
import yaml

PACKAGE = Path(__file__).resolve().parent.parent
DESCRIPTION = PACKAGE / "description"
sys.path.insert(0, str(DESCRIPTION))
import lighting_ground_truth as lgt  # noqa: E402

SETUPS = yaml.safe_load((DESCRIPTION / "lighting_setups.yaml").read_text())
CAMERA = "oakd_color"
# Rendered and ray-cast shadows differ along shadow edges by the shadow map's texel pitch and
# bias, and the ray cast samples one point per cell. They agree on 0.985 to 0.994 of the ground
# cells across the setups; 0.95 leaves room for that and nothing more.
MIN_SHADOW_AGREEMENT = 0.95
# A pixel is lit where turning the sun on raises its summed RGB by more than this. Shadowed
# pixels do not change; the margin only absorbs multisampled edge pixels.
SUN_ADDED_RGB_SUM = 12
# The shadow-boundary drive must cross one clear edge: lit ground straight before it and shadow
# after. Fractions rather than unbroken runs, so one cell on a grazing bump does not decide
# the test.
LIT_BEFORE_M = 1.5
MIN_LIT_BEFORE_FRACTION = 0.9
SHADOW_AFTER_M = 2.5
MIN_SHADOW_AFTER_FRACTION = 0.9
# Multisampling blends the disk's rim with the sky, so its outermost pixels do not clip.
MIN_CLIPPED_DISK_FRACTION = 0.8
# The 2 deg disk covers about 570 pixels of oakd_color's 1280x720 along the whole drive; half of
# that means the disk left the frame or shrank.
MIN_SUN_DISK_PIXELS = 300
DRIVE_STEP_M = 0.5


def _landmark_constant(name: str):
    """A literal constant from generate_landmarks.py, read without importing it (it needs scipy)."""
    tree = ast.parse((DESCRIPTION / "generate_landmarks.py").read_text())
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(
            getattr(target, "id", None) == name for target in node.targets
        ):
            return ast.literal_eval(node.value)
    raise AssertionError(f"generate_landmarks.py has no {name}")


def _fresh_crater():
    return (
        np.array(_landmark_constant("FRESH_CRATER_WORLD")),
        float(_landmark_constant("FRESH_CRATER_RADIUS_M")),
    )


def _forward(setup: str) -> np.ndarray:
    """Unit vector of a setup's drive heading in the world xy plane."""
    heading = math.radians(SETUPS[setup]["heading_deg"])
    return np.array([math.cos(heading), math.sin(heading), 0.0])


def _drive_frames(model, data, setup: str, camera: "_Camera"):
    """Yield (distance, colour image, sun-disk mask) at each step of the drive."""
    for distance in _drive(model, data, setup):
        yield distance, camera.color(data), camera.sun_disk(data)


def _drive(model: mujoco.MjModel, data: mujoco.MjData, setup: str):
    """Turn the base to the setup's heading, pose it at each step of its straight drive, and
    yield the distance driven. A setup without a drive yields only the spawn."""
    drive = SETUPS.get(setup, {"heading_deg": 0.0, "drive_m": 0.0})
    start = data.qpos[:3].copy()
    half_yaw = math.radians(drive["heading_deg"]) / 2
    data.qpos[3:7] = [math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)]
    forward = _forward(setup) if setup in SETUPS else np.array([1.0, 0.0, 0.0])
    for distance in np.arange(0.0, drive["drive_m"] + 1e-9, DRIVE_STEP_M):
        data.qpos[:3] = start + distance * forward
        mujoco.mj_forward(model, data)
        yield float(distance)


class _Camera:
    """One reusable renderer at CAMERA's resolution; building one per frame dominates run time."""

    def __init__(self, model: mujoco.MjModel):
        self.model = model
        self.id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, CAMERA)
        self.width, self.height = (int(v) for v in model.cam_resolution[self.id])
        self.renderer = mujoco.Renderer(model, self.height, self.width)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.renderer.close()

    def color(self, data):
        self.renderer.update_scene(data, camera=self.id)
        return self.renderer.render()

    def depth(self, data):
        self.renderer.enable_depth_rendering()
        self.renderer.update_scene(data, camera=self.id)
        depth = self.renderer.render()
        self.renderer.disable_depth_rendering()
        return depth

    def sun_disk(self, data):
        return lgt.sun_disk_mask(self.model, data, CAMERA, self.renderer)

    def ground(self, data, ground_geoms):
        """Mask of the pixels that see drawn ground."""
        self.renderer.enable_segmentation_rendering()
        try:
            self.renderer.update_scene(data, camera=self.id)
            segmentation = self.renderer.render()
        finally:
            self.renderer.disable_segmentation_rendering()
        return np.isin(segmentation[..., 0], list(ground_geoms)) & (
            segmentation[..., 1] == mujoco.mjtObj.mjOBJ_GEOM
        )


def test_camera_shadows_is_a_config_switch_that_defaults_off():
    """The shadow setups only show their shadows in the Runtime's camera images with
    camera_shadows on, and it costs camera rate, so config.yaml must expose it, off."""
    config = yaml.safe_load((PACKAGE / "config" / "config.yaml").read_text())
    urdf_params = {
        key: value
        for entry in config["hardware"]["robot_description"]["urdf_params"]
        for key, value in entry.items()
    }
    assert urdf_params.get("camera_shadows") is False

    xacro = ET.parse(DESCRIPTION / "husky_a300_mujoco.xacro").getroot()
    args = {
        el.get("name"): el.get("default")
        for el in xacro.iter("{http://www.ros.org/wiki/xacro}arg")
    }
    assert args.get("camera_shadows") == "false"
    params = {el.get("name"): el.text for el in xacro.iter("param")}
    assert "$(arg camera_shadows)" in params.get("camera_shadows", "")


def test_unknown_setup_names_the_available_keyframes():
    with pytest.raises(ValueError, match="Available: .*'default'.*'up_sun'"):
        lgt.load_setup("no_such_setup")


@pytest.mark.parametrize("setup", sorted(SETUPS))
def test_each_setup_spawns_the_base_where_the_default_keyframe_does(setup):
    """The launch anchors the map frame at the spawn pose of the keyframe mujoco_keyframe names,
    and the saved map and filter masks are drawn in that frame. A setup that moved or turned the
    spawn would rotate the map under them."""
    _, default = lgt.load_setup("default")
    _, data = lgt.load_setup(setup)
    np.testing.assert_array_equal(data.qpos, default.qpos)


@pytest.mark.parametrize("setup", sorted(SETUPS))
def test_each_setup_is_a_keyframe_with_the_sun_where_it_says(setup):
    model, data = lgt.load_setup(setup)
    elevation, _ = lgt.elevation_and_heading_deg(lgt.sun_light_direction(model, data))
    if SETUPS[setup].get("sun_below_horizon", False):
        assert elevation < 0.0, f"{setup}: sun elevation {elevation:.1f} deg"
    else:
        assert 0.0 < elevation < 90.0, f"{setup}: sun elevation {elevation:.1f} deg"


def test_default_keyframe_keeps_the_original_sun():
    """Reset Simulation and every config that does not ask for a setup use the default key, so it
    must light the scene exactly as the fixed light this replaced did."""
    model, data = lgt.load_setup("default")
    light = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_LIGHT, "sun_light")
    original_dir = np.array([0.6, 0.25, -0.35])
    np.testing.assert_allclose(data.light_xpos[light], [-14.73, -6.38, 8.35], atol=1e-9)
    np.testing.assert_allclose(
        data.light_xdir[light], original_dir / np.linalg.norm(original_dir), atol=1e-9
    )
    disk = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "sun_disk")
    assert (
        data.xpos[disk][2] < -40.0
    ), "the default setup must keep the sun disk under the terrain"


@pytest.mark.parametrize("setup", ["default", *sorted(SETUPS)])
def test_rendered_shadows_match_the_ground_truth(setup):
    """Render the drivable area top-down with the sun on and off; a pixel is lit where the sun
    adds light. That must agree with the ray-cast ground truth."""
    half, pixels = 15.0, 300  # 0.1 m per pixel, the ground truth's default resolution
    spec = mujoco.MjSpec.from_file(str(lgt.SCENE))
    spec.worldbody.add_camera(
        name="top",
        pos=[0, 0, 40],
        proj=mujoco.mjtProjection.mjPROJ_ORTHOGRAPHIC,
        fovy=2 * half,
    )
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(
        model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, setup)
    )
    mujoco.mj_forward(model, data)
    light = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_LIGHT, "sun_light")

    images = []
    for active in (1, 0):
        model.light_active[light] = active
        renderer = mujoco.Renderer(model, pixels, pixels)
        try:
            renderer.update_scene(data, camera="top")
            images.append(renderer.render().astype(int))
        finally:
            renderer.close()
    # Image row 0 is maximum y; the ground truth's row 0 is minimum y.
    rendered_lit = ((images[0] - images[1]).sum(axis=2) > SUN_ADDED_RGB_SUM)[::-1]

    truth = lgt.ground_truth(model, data, half, 2 * half / pixels)
    agreement = (rendered_lit == truth.lit)[truth.valid].mean()
    assert (
        agreement >= MIN_SHADOW_AGREEMENT
    ), f"{setup}: rendered and ray-cast shadows agree on {agreement:.3f} of the ground"


def test_up_sun_drive_keeps_the_clipped_sun_in_view():
    model, data = lgt.load_setup("up_sun")
    with _Camera(model) as camera:
        drive = list(_drive_frames(model, data, "up_sun", camera))
    for distance, image, disk in drive:
        assert (
            disk.sum() >= MIN_SUN_DISK_PIXELS
        ), f"{distance} m: the sun disk covers {disk.sum()} pixels"
        clipped = (image[disk] == 255).all(axis=1).mean()
        assert (
            clipped >= MIN_CLIPPED_DISK_FRACTION
        ), f"{distance} m: only {clipped:.2f} of the sun disk clips in {CAMERA}"


@pytest.mark.parametrize(
    "setup", ["default", *sorted(name for name in SETUPS if name != "up_sun")]
)
def test_sun_disk_stays_out_of_view_without_up_sun(setup):
    model, data = lgt.load_setup(setup)
    with _Camera(model) as camera:
        for distance in _drive(model, data, setup):
            assert not camera.sun_disk(
                data
            ).any(), f"{setup}, {distance} m: the sun disk is in view"


@pytest.mark.parametrize("setup", sorted(SETUPS))
def test_drive_stays_on_open_ground(setup):
    """The drive's centreline lies on drawn ground, not on a rock or structure."""
    model, data = lgt.load_setup(setup)
    raycaster = lgt.Raycaster(model, data)
    ground = lgt.drawn_ground_geoms(model)
    start, forward = data.qpos[:3].copy(), _forward(setup)
    for distance in np.arange(0.0, SETUPS[setup]["drive_m"] + 1e-9, 0.1):
        x, y, _ = start + distance * forward
        _, hit = raycaster.cast(
            np.array([x, y, lgt.RAY_START_Z_M]), np.array([0.0, 0.0, -1.0])
        )
        assert hit in ground, (
            f"{setup}, {distance:.1f} m: the drive hits "
            f"{mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, hit)}"
        )


def test_shadow_boundary_drive_crosses_from_lit_ground_into_a_long_shadow():
    model, data = lgt.load_setup("shadow_boundary")
    step = 0.1
    truth = lgt.ground_truth(model, data, resolution_m=step)
    start, forward = data.qpos[:2].copy(), _forward("shadow_boundary")[:2]
    lit = [
        bool(truth.lit[truth.cell_index(*(start + distance * forward))])
        for distance in np.arange(
            0.0, SETUPS["shadow_boundary"]["drive_m"] + 1e-9, step
        )
    ]
    before, after = round(LIT_BEFORE_M / step), round(SHADOW_AFTER_M / step)
    edges = [
        i * step
        for i in range(before, len(lit) - after + 1)
        if np.mean(lit[i - before : i]) >= MIN_LIT_BEFORE_FRACTION
        and 1.0 - np.mean(lit[i : i + after]) >= MIN_SHADOW_AFTER_FRACTION
    ]
    trace = "".join("L" if value else "." for value in lit)
    assert (
        edges
    ), f"no lit-to-shadow edge along the drive (L lit, . shadow, {step} m per cell): {trace}"


def test_persistent_shadow_crater_floor_stays_dark_for_the_whole_drive():
    setup = SETUPS["persistent_shadow"]
    model, data = lgt.load_setup("persistent_shadow")
    centre, radius = _fresh_crater()
    floor_radius = setup["floor_radius_fraction"] * radius

    truth = lgt.ground_truth(model, data, half_extent_m=4.5, resolution_m=0.05)
    floor = []
    for row, col in zip(*np.nonzero(truth.valid)):
        x, y = truth.cell_center(row, col)
        if math.dist((x, y), centre) <= floor_radius:
            floor.append((x, y, bool(truth.lit[row, col])))
    assert floor, "no ground cells on the crater floor"
    shadowed = [(x, y) for x, y, lit in floor if not lit]
    assert len(shadowed) == len(
        floor
    ), f"{len(floor) - len(shadowed)} of {len(floor)} crater-floor cells are lit"

    raycaster = lgt.Raycaster(model, data)
    down = np.array([0.0, 0.0, -1.0])
    points = np.array(
        [
            [
                x,
                y,
                lgt.RAY_START_Z_M
                - raycaster.cast(np.array([x, y, lgt.RAY_START_Z_M]), down)[0],
            ]
            for x, y in shadowed
        ]
    )
    with _Camera(model) as camera:
        width, height = camera.width, camera.height
        focal = 0.5 * height / math.tan(math.radians(model.cam_fovy[camera.id]) / 2)
        for distance in _drive(model, data, "persistent_shadow"):
            image = camera.color(data).astype(float).mean(axis=2)
            depth = camera.depth(data)
            local = (points - data.cam_xpos[camera.id]) @ data.cam_xmat[
                camera.id
            ].reshape(3, 3)
            values = []
            for x_c, y_c, z_c in local:
                if z_c >= 0.0:
                    continue
                u = int(width / 2 + focal * x_c / -z_c)
                v = int(height / 2 - focal * y_c / -z_c)
                # A floor point counts only where the depth render sees it, not a rim rock.
                if (
                    0 <= u < width
                    and 0 <= v < height
                    and abs(depth[v, u] + z_c) < 0.05 * -z_c + 0.02
                ):
                    values.append(image[v, u])
            assert (
                len(values) >= 50
            ), f"{distance} m: only {len(values)} crater-floor pixels in view"
            assert (
                max(values) <= setup["max_intensity"]
            ), f"{distance} m: crater floor reaches intensity {max(values):.0f}"


def _drive_lit(truth: lgt.GroundTruth, setup: str) -> list[bool]:
    """Ground-truth lit state of each drawn-ground cell along a setup's drive, 0.1 m apart."""
    start = lgt.load_setup(setup)[1].qpos[:2].copy()
    forward = _forward(setup)[:2]
    lit = []
    for distance in np.arange(0.0, SETUPS[setup]["drive_m"] + 1e-9, 0.1):
        row, col = truth.cell_index(*(start + distance * forward))
        if truth.valid[row, col]:
            lit.append(bool(truth.lit[row, col]))
    return lit


def test_high_sun_lights_almost_all_the_ground():
    model, data = lgt.load_setup("high_sun")
    truth = lgt.ground_truth(model, data)
    minimum = SETUPS["high_sun"]["min_lit_fraction"]
    area = truth.lit[truth.valid].mean()
    drive = np.mean(_drive_lit(truth, "high_sun"))
    assert area >= minimum, f"only {area:.3f} of the ground is lit"
    assert drive >= minimum, f"only {drive:.3f} of the drive is lit"


def test_grazing_sun_leaves_most_of_the_ground_in_shadow():
    model, data = lgt.load_setup("grazing_sun")
    truth = lgt.ground_truth(model, data)
    area = truth.lit[truth.valid].mean()
    assert (
        0.0 < area <= SETUPS["grazing_sun"]["max_lit_fraction"]
    ), f"{area:.3f} of the ground is lit"


def test_no_sun_lights_nothing_and_the_ground_stays_dark():
    model, data = lgt.load_setup("no_sun")
    truth = lgt.ground_truth(model, data)
    assert not truth.lit.any(), f"{truth.lit.sum()} ground cells are sunlit"
    ground_geoms = lgt.drawn_ground_geoms(model)
    with _Camera(model) as camera:
        for distance in _drive(model, data, "no_sun"):
            ground = camera.ground(data, ground_geoms)
            image = camera.color(data).astype(float).mean(axis=2)
            assert ground.sum() > 0, f"{distance} m: no ground in view"
            brightest = image[ground].max()
            assert (
                brightest <= SETUPS["no_sun"]["max_intensity"]
            ), f"{distance} m: the ground reaches intensity {brightest:.0f}"


def test_ground_truth_shadow_length_follows_the_sun_elevation(tmp_path):
    """A 1 m box on flat ground under a 30 deg sun casts a shadow 1 / tan(30 deg) m long."""
    scene = tmp_path / "box.xml"
    scene.write_text(
        """<mujoco>
          <worldbody>
            <body name="sun" mocap="true" pos="-10 0 5.77" zaxis="-0.866 0 0.5">
              <light name="sun_light" dir="0 0 -1" directional="true"/>
            </body>
            <body name="sun_disk" mocap="true" pos="0 0 -50"><geom size="0.1"/></body>
            <body name="chassis_link" pos="0 2.5 0.2">
              <freejoint/><geom type="box" size="0.2 0.2 0.2"/>
            </body>
            <geom type="plane" size="10 10 0.1" group="2"/>
            <geom type="box" pos="0 0 0.5" size="0.5 0.5 0.5" group="1"/>
          </worldbody>
        </mujoco>"""
    )
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    truth = lgt.ground_truth(model, data, half_extent_m=4.0, resolution_m=0.05)

    row = truth.cell_index(0.0, 0.0)[0]
    shadow_x = [
        truth.cell_center(row, col)[0]
        for col in range(truth.lit.shape[1])
        if not truth.lit[row, col] and truth.cell_center(row, col)[0] > 0.5
    ]
    expected = 0.5 + 1.0 / math.tan(math.radians(30.0))
    assert max(shadow_x) == pytest.approx(expected, abs=0.1)
    # The rover body is not an occluder: the ground its 0.4 m box would shadow stays lit.
    assert truth.lit[truth.cell_index(0.6, 2.5)]
    # The box's lit top is not ground, and neither is the ground the rover stands on.
    assert not truth.valid[truth.cell_index(0.0, 0.0)]
    assert truth.valid[truth.cell_index(0.0, 2.5)]
