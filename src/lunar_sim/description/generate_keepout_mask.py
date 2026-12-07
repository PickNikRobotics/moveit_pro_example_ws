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

"""Generate lunar_sim's semantic Nav2 filter masks from fixed scene geometry.

The masks are independent of the localization occupancy map. The keep-out mask
marks every fixed moon-base structure, the scene-camera mast, and the
inside-foot safety strip of the authored berm and access-road walls. Natural
terrain and rocks stay free. The speed mask marks a slow zone around the same
fixed structures, so the base approaches them at reduced speed.
"""

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
import yaml

HERE = Path(__file__).resolve().parent
PACKAGE = HERE.parent
SCENE = HERE / "husky_scene.xml"
MOON_BASE = HERE / "moon_base_geoms.xml"
DEFAULT_OUTPUT = PACKAGE / "maps"
RESOLUTION_M = 0.05
WORLD_BOUNDS_M = (-20.0, -20.0, 20.0, 24.0)
BERM_SAFETY_M = 0.30
# Width of the slow zone around fixed structures, and the speed limit inside it
# as a percentage of the controller's maximum speed.
SLOW_ZONE_M = 1.5
SLOW_ZONE_PERCENT = 50
# The garage remains enterable: only its three walls are fixed hazards.
GARAGE_GEOMS = {
    "moon_base_garage_wall_left",
    "moon_base_garage_wall_right",
    "moon_base_garage_wall_back",
}


def _values(element, attribute, default):
    """Parse a space-separated MJCF vector."""
    return np.array([float(value) for value in element.get(attribute, default).split()])


def _rotation(element):
    """Return the rotation for the scene's intrinsic xyz Euler convention."""
    if any(
        element.get(attribute) for attribute in ("quat", "axisangle", "xyaxes", "zaxis")
    ):
        raise ValueError(f"{element.get('name')}: unsupported orientation; use euler")
    roll, pitch, yaw = _values(element, "euler", "0 0 0")
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        @ np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    )


def _convex_hull(points):
    """Return the boundary of projected box corners in counterclockwise order."""
    points = sorted(set(map(tuple, points)))

    def half_hull(ordered):
        hull = []
        for point in ordered:
            while len(hull) >= 2:
                a, b = np.array(hull[-2:])
                edge, offset = b - a, np.array(point) - b
                if edge[0] * offset[1] - edge[1] * offset[0] > 0:
                    break
                hull.pop()
            hull.append(point)
        return hull

    return np.array(half_hull(points)[:-1] + half_hull(reversed(points))[:-1])


def _round_geom_polygon(geom, kind, size, body_rotation, body_pos):
    """Conservatively project a cylinder or capsule using supporting tangents."""
    if geom.get("fromto"):
        endpoints = _values(geom, "fromto", "0 0 0 0 0 0").reshape(2, 3)
        direction = endpoints[1] - endpoints[0]
        length = np.linalg.norm(direction)
        if length <= 1e-9:
            raise ValueError(f"{geom.get('name')}: fromto endpoints must differ")
        axis = direction / length
    else:
        axis = _rotation(geom)[:, 2]
        endpoints = (
            _values(geom, "pos", "0 0 0")
            + np.array([-size[1], size[1]])[:, None] * axis
        )
    endpoints = endpoints @ body_rotation.T + body_pos
    axis = body_rotation @ axis
    angles = np.linspace(0.0, 2.0 * math.pi, 96, endpoint=False)
    normals = np.column_stack((np.cos(angles), np.sin(angles)))
    support = (normals @ endpoints[:, :2].T).max(axis=1)
    support += size[0] * (
        1.0
        if kind == "capsule"
        else np.sqrt(np.maximum(0.0, 1.0 - (normals @ axis[:2]) ** 2))
    )
    return np.linalg.solve(
        np.stack((normals, np.roll(normals, -1, axis=0)), axis=1),
        np.stack((support, np.roll(support, -1)), axis=1)[..., None],
    )[..., 0]


def _body_geom_polygons(body, selected=None):
    """Project a fixed body's selected primitive geoms into world XY."""
    body_pos = _values(body, "pos", "0 0 0")
    body_rotation = _rotation(body)
    polygons = []
    for geom in body.findall("geom"):
        if selected is not None and geom.get("name") not in selected:
            continue
        geom_pos = _values(geom, "pos", "0 0 0")
        geom_rotation = _rotation(geom)
        kind = geom.get("type", "sphere")
        size = _values(geom, "size", "0")
        if kind == "box":
            corners = (
                np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
                * size
            )
            world_corners = (
                corners @ geom_rotation.T + geom_pos
            ) @ body_rotation.T + body_pos
            polygon = _convex_hull(world_corners[:, :2])
        elif kind in {"cylinder", "capsule"}:
            polygon = _round_geom_polygon(geom, kind, size, body_rotation, body_pos)
        elif kind == "sphere":
            angles = np.linspace(0.0, 2.0 * math.pi, 96, endpoint=False)
            polygon = np.column_stack((np.cos(angles), np.sin(angles))) * size[0]
            polygon += (body_rotation @ geom_pos + body_pos)[:2]
        else:
            raise ValueError(f"{geom.get('name')}: unsupported fixed geom type {kind}")
        polygons.append(polygon)
    return polygons


def fixed_structure_polygons():
    """World polygons for all fixed non-traversable structures."""
    root = ET.parse(MOON_BASE).getroot()
    polygons = []
    for body in root.findall("body"):
        selected = GARAGE_GEOMS if body.get("name") == "moon_base_garage" else None
        polygons.extend(_body_geom_polygons(body, selected))
    scene = ET.parse(SCENE).getroot()
    mast = scene.find(".//body[@name='scene_camera_mast']")
    if mast is None:
        raise ValueError("husky_scene.xml has no scene_camera_mast body")
    polygons.extend(_body_geom_polygons(mast))
    return polygons


def _spawn_pose():
    """World pose of map origin from the selected default keyframe."""
    key = ET.parse(SCENE).getroot().find("keyframe/key[@name='default']")
    if key is None:
        raise ValueError("husky_scene.xml has no default keyframe")
    x, y, _, qw, qx, qy, qz = (float(value) for value in key.get("qpos").split()[:7])
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return np.array([x, y]), yaw


def _world_grid():
    xmin, ymin, xmax, ymax = WORLD_BOUNDS_M
    width = round((xmax - xmin) / RESOLUTION_M)
    height = round((ymax - ymin) / RESOLUTION_M)
    xs = xmin + (np.arange(width) + 0.5) * RESOLUTION_M
    ys = ymin + (np.arange(height) + 0.5) * RESOLUTION_M
    return xs, ys


def _polygon_cell_coverage(x, y, polygon):
    """Rasterize convex polygon/cell intersections using separating axes."""
    half_cell = RESOLUTION_M / 2.0
    lo, hi = polygon.min(axis=0) - half_cell, polygon.max(axis=0) + half_cell
    selected = (x >= lo[0]) & (x <= hi[0]) & (y >= lo[1]) & (y <= hi[1])
    centers = np.column_stack((x[selected], y[selected]))
    intersects = np.ones(len(centers), dtype=bool)
    edges = np.roll(polygon, -1, axis=0) - polygon
    for edge in edges:
        normal = np.array([-edge[1], edge[0]])
        support = polygon @ normal
        cell_centers = centers @ normal
        cell_radius = half_cell * np.abs(normal).sum()
        intersects &= (cell_centers + cell_radius >= support.min() - 1e-12) & (
            cell_centers - cell_radius <= support.max() + 1e-12
        )
    coverage = np.zeros(x.shape, dtype=bool)
    coverage[selected] = intersects
    return coverage


def _dilate(mask, radius_m):
    """Conservatively grow occupied cells by a circular radius."""
    limit_m = radius_m + RESOLUTION_M / math.sqrt(2.0)
    radius = math.ceil(limit_m / RESOLUTION_M)
    out = np.zeros_like(mask)
    for dx in range(-radius, radius + 1):
        for dy in range(-radius, radius + 1):
            distance_m = math.hypot(dx, dy) * RESOLUTION_M
            if distance_m <= limit_m or math.isclose(
                distance_m, limit_m, rel_tol=1e-12
            ):
                src_x = slice(max(0, -dx), min(mask.shape[1], mask.shape[1] - dx))
                src_y = slice(max(0, -dy), min(mask.shape[0], mask.shape[0] - dy))
                dst_x = slice(max(0, dx), min(mask.shape[1], mask.shape[1] + dx))
                dst_y = slice(max(0, dy), min(mask.shape[0], mask.shape[0] + dy))
                out[dst_y, dst_x] |= mask[src_y, src_x]
    return out


def _berm_safety_mask(world_x, world_y):
    """Cells just inside the authored berm and road-wall feet, with lane/end open.

    The exact seeded foot wobbles up to 0.6 m outward. Marking that complete authored
    range keeps the strip conservative without importing the SciPy-based terrain generator.
    """
    outer_m = 15.0
    berm_width_m = 2.0
    wobble_m = 0.6
    road_x_m = -4.5
    road_lane_half_m = 1.5
    road_end_m = 19.0
    foot_min = outer_m - berm_width_m
    square_distance = np.maximum(np.abs(world_x), np.abs(world_y))
    square_strip = (square_distance >= foot_min - BERM_SAFETY_M) & (
        square_distance <= foot_min + wobble_m
    )
    lane_lo = foot_min - 1.0
    in_opening = (np.abs(world_x - road_x_m) < road_lane_half_m) & (world_y >= lane_lo)
    square_strip &= ~in_opening

    left_foot = road_x_m - road_lane_half_m
    right_foot = road_x_m + road_lane_half_m
    road_span = (world_y >= lane_lo) & (world_y <= road_end_m)
    left_strip = (world_x >= left_foot) & (world_x <= left_foot + BERM_SAFETY_M)
    right_strip = (world_x <= right_foot) & (world_x >= right_foot - BERM_SAFETY_M)
    return square_strip | (road_span & (left_strip | right_strip))


def generate():
    """Return the PGM raster and YAML metadata."""
    xs, ys = _world_grid()
    world_x, world_y = np.meshgrid(xs, ys)
    occupied = np.zeros(world_x.shape, dtype=bool)
    for polygon in fixed_structure_polygons():
        occupied |= _polygon_cell_coverage(world_x, world_y, polygon)
    occupied |= _berm_safety_mask(world_x, world_y)
    occupied = _dilate(occupied, RESOLUTION_M / math.sqrt(2.0))

    spawn, yaw = _spawn_pose()
    if abs(yaw) > 1e-9:
        raise ValueError(
            "nonzero default-keyframe yaw is not supported by the axis-aligned mask"
        )
    xmin, ymin, _, _ = WORLD_BOUNDS_M
    image = np.where(np.flipud(occupied), 0, 254).astype(np.uint8)
    metadata = {
        "image": "lunar_keepout_mask.pgm",
        "mode": "trinary",
        "resolution": RESOLUTION_M,
        "origin": [float(xmin - spawn[0]), float(ymin - spawn[1]), 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.196,
    }
    return image, metadata


def generate_speed():
    """Return the speed-mask PGM raster and YAML metadata.

    The mask is read in raw mode, so each pixel is the OccupancyGrid value itself:
    0 means no limit and SLOW_ZONE_PERCENT is the limit with base 0, multiplier 1.
    """
    xs, ys = _world_grid()
    world_x, world_y = np.meshgrid(xs, ys)
    structures = np.zeros(world_x.shape, dtype=bool)
    for polygon in fixed_structure_polygons():
        structures |= _polygon_cell_coverage(world_x, world_y, polygon)
    slow = _dilate(structures, SLOW_ZONE_M)

    spawn, _ = _spawn_pose()
    xmin, ymin, _, _ = WORLD_BOUNDS_M
    image = np.where(np.flipud(slow), SLOW_ZONE_PERCENT, 0).astype(np.uint8)
    metadata = {
        "image": "lunar_speed_mask.pgm",
        "mode": "raw",
        "resolution": RESOLUTION_M,
        "origin": [float(xmin - spawn[0]), float(ymin - spawn[1]), 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.196,
    }
    return image, metadata


def _write_pair(output, image, metadata):
    image_path = output / metadata["image"]
    Image.fromarray(image, mode="L").save(image_path)
    # pre-commit's generic end-of-file check requires a trailing newline even for binary PGM.
    with image_path.open("ab") as stream:
        stream.write(b"\n")
    (output / image_path.with_suffix(".yaml").name).write_text(
        yaml.safe_dump(metadata, sort_keys=False)
    )


def write(output):
    """Write the deterministic keep-out and speed PGM/YAML pairs."""
    output.mkdir(parents=True, exist_ok=True)
    _write_pair(output, *generate())
    _write_pair(output, *generate_speed())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    write(args.output)


if __name__ == "__main__":
    main()
