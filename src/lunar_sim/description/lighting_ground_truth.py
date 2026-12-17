#!/usr/bin/env python3

# Copyright 2026 PickNik Inc.
#
# Redistribution and use in source and binary forms, with or without modification, are permitted
# provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright notice, this list of
#      conditions and the following disclaimer.
#    * Redistributions in binary form must reproduce the above copyright notice, this list of
#      conditions and the following disclaimer in the documentation and/or other materials
#      provided with the distribution.
#    * Neither the name of the PickNik Inc. nor the names of its contributors may be used to
#      endorse or promote products derived from this software without specific prior written
#      permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR
# IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY
# AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
# CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
# THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
# OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Ground-truth lit and shadow regions for a lunar_sim lighting setup.

Each lighting setup is a keyframe in husky_scene.xml that poses the `sun` mocap body (and, for
up-sun, the `sun_disk` mocap body). This script loads the scene, applies one keyframe, and
ray-casts the sun direction from the visible ground with `mj_ray`:

- A ground cell is *lit* when its surface faces the sun and nothing rendered blocks the ray to it.
- Otherwise it is *shadow*. The rover and the sun disk are not occluders, so the result
  describes the static scene, not the rover's own moving shadow.
- A cell whose top surface is not drawn ground, such as under a rock or a structure, is *no
  ground*. Those geoms still cast shadows on the ground around them.

Saturation is not a ground class here. MuJoCo shades with a diffuse `n.l` term and has no exposure,
glare, or forward-scattering model, so no sun pose clips the ground in a camera image. The up-sun
setup instead puts an emissive sun disk in the sky; `--camera` writes the image-space mask of that
disk, which is the region that clips. Results from these setups therefore do not transfer to real
lunar lighting.

Example:
    python3 lighting_ground_truth.py shadow_boundary --output /tmp/shadow_boundary
    python3 lighting_ground_truth.py up_sun --camera oakd_color --output /tmp/up_sun
"""

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

SCENE = Path(__file__).resolve().parent / "husky_scene.xml"

# Geom groups the cameras draw (mjvOption's default). Group 3 is the hidden collision ground,
# which is finer than the drawn ground and would disagree with the rendered shadows.
RENDERED_GROUPS = np.array([1, 1, 1, 0, 0, 0], dtype=np.uint8)
# The drawn terrain: the visual heightfields, which sit in group 2 on the world body.
GROUND_GROUP = 2
ROVER_ROOT_BODY = "chassis_link"
# The sun disk lies along every shadow ray of the up-sun setup; it is the sun, not an occluder.
SUN_DISK_BODY = "sun_disk"
# Starts each cell's down-ray above every rendered caster in the drivable area.
RAY_START_Z_M = 30.0
# Lifts each shadow ray off the ground so it does not hit the surface it starts on.
SURFACE_OFFSET_M = 1e-3


@dataclass(frozen=True)
class GroundTruth:
    """Lit and shadow cells on an axis-aligned world grid.

    Row 0 is the minimum y and column 0 the minimum x, so `lit[row, col]` is the cell centred at
    (`origin_xy[0] + (col + 0.5) * resolution_m`, `origin_xy[1] + (row + 0.5) * resolution_m`).
    `valid` is false where a cell's top surface is not drawn ground, or nothing lies under it.
    """

    origin_xy: tuple[float, float]
    resolution_m: float
    lit: np.ndarray
    valid: np.ndarray
    sun_elevation_deg: float
    light_heading_deg: float

    def cell_center(self, row: int, col: int) -> tuple[float, float]:
        return (
            self.origin_xy[0] + (col + 0.5) * self.resolution_m,
            self.origin_xy[1] + (row + 0.5) * self.resolution_m,
        )

    def cell_index(self, x_m: float, y_m: float) -> tuple[int, int]:
        col = math.floor((x_m - self.origin_xy[0]) / self.resolution_m)
        row = math.floor((y_m - self.origin_xy[1]) / self.resolution_m)
        return row, col


def load_setup(
    keyframe: str, scene: Path = SCENE
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Compile the scene and apply one lighting-setup keyframe."""
    model = mujoco.MjModel.from_xml_path(str(scene))
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, keyframe)
    if key < 0:
        names = [
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_KEY, k)
            for k in range(model.nkey)
        ]
        raise ValueError(
            f"Keyframe {keyframe!r} is not in {scene.name}. Available: {names}."
        )
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, key)
    mujoco.mj_forward(model, data)
    return model, data


def sun_light_direction(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    """World direction the sunlight travels, from the posed `sun_light`."""
    light = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_LIGHT, "sun_light")
    if light < 0:
        raise ValueError("The scene has no light named 'sun_light'.")
    direction = np.array(data.light_xdir[light])
    return direction / np.linalg.norm(direction)


def drawn_ground_geoms(model: mujoco.MjModel) -> frozenset[int]:
    """Ids of the drawn terrain geoms; a rock or structure on top of them is not ground."""
    return frozenset(
        geom
        for geom in range(model.ngeom)
        if model.geom_group[geom] == GROUND_GROUP
        and model.body_rootid[model.geom_bodyid[geom]] == 0
    )


def elevation_and_heading_deg(direction: np.ndarray) -> tuple[float, float]:
    """Sun elevation above the horizon, and the compass heading the light travels toward."""
    elevation = math.degrees(math.asin(-direction[2]))
    heading = math.degrees(math.atan2(direction[1], direction[0])) % 360.0
    return elevation, heading


class Raycaster:
    """Casts rays against the rendered geoms, passing through the rover and the sun disk."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.model = model
        self.data = data
        skipped_roots = set()
        for name in (ROVER_ROOT_BODY, SUN_DISK_BODY):
            body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
            if body < 0:
                raise ValueError(f"The scene has no body named {name!r}.")
            skipped_roots.add(int(model.body_rootid[body]))
        self.skipped_roots = skipped_roots
        self._geom = np.zeros(1, dtype=np.int32)

    def _is_skipped(self, geom: int) -> bool:
        return (
            int(self.model.body_rootid[self.model.geom_bodyid[geom]])
            in self.skipped_roots
        )

    def cast(self, origin: np.ndarray, direction: np.ndarray) -> tuple[float, int]:
        """Distance to, and id of, the first geom hit along a unit ray; (-1, -1) for none."""
        start = np.array(origin, dtype=float)
        travelled = 0.0
        while True:
            distance = mujoco.mj_ray(
                self.model,
                self.data,
                start,
                direction,
                RENDERED_GROUPS,
                1,
                -1,
                self._geom,
            )
            if distance < 0:
                return -1.0, -1
            if not self._is_skipped(int(self._geom[0])):
                return travelled + distance, int(self._geom[0])
            # Step past the skipped geom and keep looking.
            step = distance + SURFACE_OFFSET_M
            start = start + step * direction
            travelled += step


def ground_truth(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    half_extent_m: float = 15.0,
    resolution_m: float = 0.1,
) -> GroundTruth:
    """Classify each cell of a square grid centred on the world origin as lit or shadow."""
    cells = round(2 * half_extent_m / resolution_m)
    origin = (-half_extent_m, -half_extent_m)
    raycaster = Raycaster(model, data)
    ground = drawn_ground_geoms(model)
    down = np.array([0.0, 0.0, -1.0])
    to_sun = -sun_light_direction(model, data)

    def ground_height(x: float, y: float) -> float:
        """Height of the drawn ground at (x, y), or NaN where something else is on top."""
        distance, geom = raycaster.cast(np.array([x, y, RAY_START_Z_M]), down)
        return RAY_START_Z_M - distance if geom in ground else math.nan

    # Sample heights on the cell corners too, so each cell gets a surface normal.
    corners = cells + 1
    heights = np.full((corners, corners), np.nan)
    for row in range(corners):
        y = origin[1] + row * resolution_m
        for col in range(corners):
            heights[row, col] = ground_height(origin[0] + col * resolution_m, y)

    lit = np.zeros((cells, cells), dtype=bool)
    valid = np.zeros((cells, cells), dtype=bool)
    for row in range(cells):
        y = origin[1] + (row + 0.5) * resolution_m
        for col in range(cells):
            patch = heights[row : row + 2, col : col + 2]
            if np.isnan(patch).any():
                continue
            x = origin[0] + (col + 0.5) * resolution_m
            # The shadow ray starts on the surface at the cell centre. The corners' mean lies under
            # a convex surface, where the ray would hit the ground it starts from.
            centre_z = ground_height(x, y)
            if math.isnan(centre_z):
                continue
            valid[row, col] = True
            dz_dx = ((patch[0, 1] + patch[1, 1]) - (patch[0, 0] + patch[1, 0])) / (
                2 * resolution_m
            )
            dz_dy = ((patch[1, 0] + patch[1, 1]) - (patch[0, 0] + patch[0, 1])) / (
                2 * resolution_m
            )
            normal = np.array([-dz_dx, -dz_dy, 1.0])
            normal /= np.linalg.norm(normal)
            if normal @ to_sun <= 0.0:
                continue  # Faces away from the sun.
            surface = np.array([x, y, centre_z]) + SURFACE_OFFSET_M * normal
            lit[row, col] = raycaster.cast(surface, to_sun)[0] < 0

    elevation, heading = elevation_and_heading_deg(-to_sun)
    return GroundTruth(origin, resolution_m, lit, valid, elevation, heading)


def sun_disk_mask(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    camera: str,
    renderer: mujoco.Renderer | None = None,
) -> np.ndarray:
    """Image-space mask of the emissive sun disk in one camera.

    Without `renderer`, renders at the camera's resolution with a renderer of its own. A caller
    rendering many frames passes one, which this switches to segmentation and back.
    """
    cam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera)
    disk = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "sun_disk")
    if cam < 0 or disk < 0:
        raise ValueError(f"The scene needs a camera {camera!r} and a geom 'sun_disk'.")
    owned = renderer is None
    if owned:
        width, height = (int(v) for v in model.cam_resolution[cam])
        renderer = mujoco.Renderer(model, height, width)
    try:
        renderer.enable_segmentation_rendering()
        renderer.update_scene(data, camera=cam)
        segmentation = renderer.render()
    finally:
        renderer.disable_segmentation_rendering()
        if owned:
            renderer.close()
    return (segmentation[..., 0] == disk) & (
        segmentation[..., 1] == mujoco.mjtObj.mjOBJ_GEOM
    )


def write(result: GroundTruth, output: Path) -> None:
    """Write `<output>.png` (255 lit, 0 shadow, 128 no ground; image row 0 is maximum y) and
    `<output>.json` with the grid geometry and sun pose."""
    output.parent.mkdir(parents=True, exist_ok=True)
    image = np.where(result.valid, np.where(result.lit, 255, 0), 128).astype(np.uint8)
    Image.fromarray(image[::-1]).save(output.with_suffix(".png"))
    metadata = {
        "frame": "world",
        "origin_xy_m": list(result.origin_xy),
        "resolution_m": result.resolution_m,
        "cells": list(result.lit.shape),
        "png_values": {"lit": 255, "shadow": 0, "no_ground": 128},
        "png_row_0": "maximum y",
        "sun_elevation_deg": round(result.sun_elevation_deg, 3),
        "light_heading_deg": round(result.light_heading_deg, 3),
        "lit_fraction": round(float(result.lit[result.valid].mean()), 4),
    }
    output.with_suffix(".json").write_text(json.dumps(metadata, indent=2) + "\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("keyframe", help="Lighting-setup keyframe in husky_scene.xml.")
    parser.add_argument(
        "--output", type=Path, required=True, help="Output path without suffix."
    )
    parser.add_argument(
        "--resolution", type=float, default=0.1, help="Cell size in metres."
    )
    parser.add_argument(
        "--half-extent", type=float, default=15.0, help="Half grid width in metres."
    )
    parser.add_argument(
        "--camera", help="Also write <output>_<camera>_sun_disk.png for this camera."
    )
    args = parser.parse_args()

    model, data = load_setup(args.keyframe)
    result = ground_truth(model, data, args.half_extent, args.resolution)
    write(result, args.output)
    if args.camera:
        mask = sun_disk_mask(model, data, args.camera)
        path = args.output.parent / f"{args.output.name}_{args.camera}_sun_disk.png"
        Image.fromarray((mask * 255).astype(np.uint8)).save(path)
        print(f"{args.camera}: {int(mask.sum())} sun-disk pixels")
    print(
        f"{args.keyframe}: sun elevation {result.sun_elevation_deg:.1f} deg, light heading "
        f"{result.light_heading_deg:.1f} deg, lit fraction {result.lit[result.valid].mean():.3f}"
    )


if __name__ == "__main__":
    main()
