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

"""Contract tests for lunar_sim's generated Nav2 speed-zone mask."""

import importlib.util
import math
from pathlib import Path

import numpy as np
from PIL import Image
import pytest
import yaml

PACKAGE = Path(__file__).resolve().parent.parent
GENERATOR_PATH = PACKAGE / "description" / "generate_keepout_mask.py"
MAPS = PACKAGE / "maps"
PARAMS = PACKAGE / "params" / "nav2_params.yaml"
SPEC = importlib.util.spec_from_file_location("generate_keepout_mask", GENERATOR_PATH)
assert SPEC is not None and SPEC.loader is not None
GENERATOR = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(GENERATOR)


def _committed():
    metadata = yaml.safe_load((MAPS / "lunar_speed_mask.yaml").read_text())
    image = np.array(Image.open(MAPS / metadata["image"]))
    return image, metadata


def _speed_value(image, metadata, world_x, world_y):
    """Raw-mode OccupancyGrid value at a world point, as SpeedFilter reads it."""
    spawn, _ = GENERATOR._spawn_pose()
    map_x, map_y = world_x - spawn[0], world_y - spawn[1]
    col = math.floor((map_x - metadata["origin"][0]) / metadata["resolution"])
    row_from_bottom = math.floor(
        (map_y - metadata["origin"][1]) / metadata["resolution"]
    )
    height, width = image.shape
    row = height - 1 - row_from_bottom
    assert 0 <= row < height and 0 <= col < width
    return int(image[row, col])


def test_committed_mask_matches_generator() -> None:
    """The checked-in mask remains byte-for-byte derived from scene geometry."""
    generated_image, generated_metadata = GENERATOR.generate_speed()
    committed_image, committed_metadata = _committed()
    assert committed_metadata == generated_metadata
    np.testing.assert_array_equal(committed_image, generated_image)


def test_mask_aligns_with_keepout_mask() -> None:
    """Both filter masks share one grid, so a zone sits where its structure does."""
    _, speed = _committed()
    keepout = yaml.safe_load((MAPS / "lunar_keepout_mask.yaml").read_text())
    for key in ("resolution", "origin"):
        assert speed[key] == keepout[key]


def test_mask_holds_only_no_limit_and_the_slow_zone_percentage() -> None:
    """Raw mode passes pixels through, so every cell is 0 (no limit) or the limit."""
    image, metadata = _committed()
    assert metadata["mode"] == "raw"
    assert set(np.unique(image)) == {0, GENERATOR.SLOW_ZONE_PERCENT}


def test_filter_info_reads_cells_as_percent() -> None:
    """The info server tells SpeedFilter each cell is a percentage, unscaled."""
    params = yaml.safe_load(PARAMS.read_text())
    info = params["speed_costmap_filter_info_server"]["ros__parameters"]
    assert info["type"] == 1
    assert info["base"] == 0.0
    assert info["multiplier"] == 1.0
    assert info["mask_topic"] == (
        params["speed_filter_mask_server"]["ros__parameters"]["topic_name"]
    )


def test_controller_listens_where_the_filter_publishes() -> None:
    """A mismatched speed_limit_topic would leave the zones without effect."""
    params = yaml.safe_load(PARAMS.read_text())
    costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert "speed_filter" in costmap["filters"]
    assert costmap["speed_filter"]["filter_info_topic"] == (
        params["speed_costmap_filter_info_server"]["ros__parameters"][
            "filter_info_topic"
        ]
    )
    controller = params["controller_server"]["ros__parameters"]
    assert (
        controller["speed_limit_topic"] == costmap["speed_filter"]["speed_limit_topic"]
    )


@pytest.mark.parametrize(
    ("world_x", "world_y"),
    [
        (-2.0, 6.6),  # habitat
        (7.0, 6.6),  # landing pad and lander
        (-1.0, -5.25),  # camera mast base
        (-1.0, -4.25),  # 1 m from the mast, outside its keep-out
    ],
)
def test_fixed_structures_and_their_surroundings_are_slow(world_x, world_y) -> None:
    """The base slows down on and around every fixed structure."""
    image, metadata = _committed()
    assert (
        _speed_value(image, metadata, world_x, world_y) == GENERATOR.SLOW_ZONE_PERCENT
    )


@pytest.mark.parametrize(
    ("world_x", "world_y"),
    [
        (-0.30, 0.50),  # spawn
        (5.0, -5.0),  # ordinary natural terrain
        (-4.5, 17.0),  # access lane
    ],
)
def test_open_terrain_has_no_limit(world_x, world_y) -> None:
    """Away from structures the base drives at full speed."""
    image, metadata = _committed()
    assert _speed_value(image, metadata, world_x, world_y) == 0
