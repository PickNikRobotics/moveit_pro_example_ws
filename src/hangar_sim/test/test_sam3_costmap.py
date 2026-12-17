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

"""Exercise the configured camera layer against a real Nav2 costmap."""

import copy
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
NAV2_PARAMS = PACKAGE / "params/nav2_params.yaml"
MARK_OBJECTIVE = PACKAGE / "objectives/mark_sam3_navigation_obstacles.xml"
CAMERA_FRAME = "wrist_camera_optical_frame"
OBSTACLE_X = 1.0


@pytest.fixture(params=["world", "odom"])
def costmap(tmp_path, request):
    """Run an isolated costmap using hangar's actual camera observation settings."""
    parameters = copy.deepcopy(
        yaml.safe_load(NAV2_PARAMS.read_text())["local_costmap"]["local_costmap"][
            "ros__parameters"
        ]
    )
    parameters.update(
        use_sim_time=False,
        global_frame=request.param,
        robot_base_frame="test_base",
        rolling_window=False,
        origin_x=-2.0,
        origin_y=-2.0,
        plugins=["camera_obstacle_layer"],
        track_unknown_space=False,
    )
    parameters["camera_obstacle_layer"]["footprint_clearing_enabled"] = False
    config = tmp_path / "costmap.yaml"
    config.write_text(yaml.safe_dump({"/**": {"ros__parameters": parameters}}))
    log = (tmp_path / "costmap.log").open("w+")
    node = None
    initialized = False
    processes = []
    try:
        rclpy.init()
        initialized = True
        node = rclpy.create_node("test_sam3_costmap")
        broadcaster = StaticTransformBroadcaster(node)
        transforms = []
        for frame in ("test_base", CAMERA_FRAME):
            transform = TransformStamped()
            transform.header.frame_id = "world"
            transform.child_frame_id = frame
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        if request.param == "odom":
            transform = TransformStamped()
            transform.header.frame_id = "odom"
            transform.child_frame_id = "world"
            transform.transform.translation.x = 0.5
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        broadcaster.sendTransform(transforms)
        latest = []
        node.create_subscription(
            OccupancyGrid,
            "/camera_test/costmap",
            lambda msg: latest.append(msg),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        marking = node.create_publisher(PointCloud2, "/sam3/obstacle_points", 10)
        clearing = node.create_publisher(PointCloud2, "/sam3/clearing_points", 10)
        processes.append(
            subprocess.Popen(
                [
                    "ros2",
                    "run",
                    "nav2_costmap_2d",
                    "nav2_costmap_2d",
                    "--ros-args",
                    "-r",
                    "__node:=costmap",
                    "-r",
                    "__ns:=/camera_test",
                    "--params-file",
                    str(config),
                ],
                stdout=log,
                stderr=log,
                start_new_session=True,
            )
        )
        processes.append(
            subprocess.Popen(
                [
                    "ros2",
                    "run",
                    "nav2_lifecycle_manager",
                    "lifecycle_manager",
                    "--ros-args",
                    "-r",
                    "__node:=camera_test_manager",
                    "-p",
                    "autostart:=true",
                    "-p",
                    "node_names:=[/camera_test/costmap]",
                    "-p",
                    "bond_timeout:=0.0",
                ],
                stdout=log,
                stderr=log,
                start_new_session=True,
            )
        )
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and not (
            latest
            and marking.get_subscription_count()
            and clearing.get_subscription_count()
        ):
            header = Header(
                frame_id=CAMERA_FRAME,
                stamp=node.get_clock().now().to_msg(),
            )
            marking.publish(create_cloud_xyz32(header, []))
            clearing.publish(create_cloud_xyz32(header, []))
            rclpy.spin_once(node, timeout_sec=0.1)
        log.flush()
        diagnostics = (tmp_path / "costmap.log").read_text()
        assert latest, diagnostics
        assert marking.get_subscription_count(), diagnostics
        assert clearing.get_subscription_count(), diagnostics
        yield node, latest, marking, clearing, request.param
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
        if node is not None:
            node.destroy_node()
        if initialized:
            rclpy.shutdown()
        log.close()


def _probe(costmap):
    """Return publish, wait_for, and hold helpers bound to the costmap fixture."""
    node, latest, marking, clearing, global_frame = costmap

    def publish(publisher, points):
        header = (
            Header(frame_id="world")
            if publisher is marking
            else Header(frame_id=CAMERA_FRAME, stamp=node.get_clock().now().to_msg())
        )
        publisher.publish(create_cloud_xyz32(header, points))

    def cell():
        grid = latest[-1]
        x = int(
            (
                OBSTACLE_X
                + 0.01
                + (0.5 if global_frame == "odom" else 0.0)
                - grid.info.origin.position.x
            )
            / grid.info.resolution
        )
        y = int((0.01 - grid.info.origin.position.y) / grid.info.resolution)
        return grid.data[y * grid.info.width + x]

    def wait_for(phase, expected, points, publisher):
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            publish(publisher, points)
            rclpy.spin_once(node, timeout_sec=0.1)
            if cell() == expected:
                return
        pytest.fail(f"{phase}: cost {cell()}, expected {expected}")

    def hold(phase, expected, points, publisher, seconds=1.0):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            publish(publisher, points)
            rclpy.spin_once(node, timeout_sec=0.1)
            assert cell() == expected, f"{phase}: cost {cell()}, expected {expected}"

    return publish, wait_for, hold


def test_marks_persist_without_detections_and_clear_with_depth(costmap) -> None:
    """Empty detections retain cost; only a new depth ray through the cell clears it."""
    node, _, marking, clearing, _ = costmap
    publish, wait_for, hold = _probe(costmap)

    wait_for("first scan", 100, [(OBSTACLE_X + 0.01, 0.01, 0.1)], marking)
    # Clearing runs before marking, so a retained detection must survive both sources.
    hold("retained detection", 100, [(2.0, 0.01, 0.1)], clearing)
    publish(clearing, [])
    rclpy.spin_once(node, timeout_sec=0.2)
    # Replace the retained observation without claiming that empty space was seen.
    hold("empty detection", 100, [], marking)
    wait_for("depth over mark", 0, [(2.0, 0.01, 0.1)], clearing)


def test_rescan_without_depth_over_mark_keeps_it(costmap) -> None:
    """A rescan published clearing-first keeps a mark its new depth does not cover."""
    _, _, marking, clearing, _ = costmap
    _, wait_for, hold = _probe(costmap)

    wait_for("first scan", 100, [(OBSTACLE_X + 0.01, 0.01, 0.1)], marking)
    # The first scan's retained depth crosses the mark; its retained marking re-marks it.
    hold("first scan", 100, [(2.0, 0.01, 0.1)], clearing)
    # The rescan looks away from the mark: new depth first, then a marking without it.
    hold("rescan depth", 100, [(-1.0, 0.01, 0.1)], clearing, seconds=2.0)
    # This step fails if the marking arrives while the first scan's depth is still retained.
    hold("rescan marking", 100, [], marking)
    wait_for("depth over mark", 0, [(2.0, 0.01, 0.1)], clearing)


def test_rescan_of_present_object_keeps_mark(costmap) -> None:
    """A clearing-first rescan whose depth crosses a still-detected object never drops its cost."""
    _, _, marking, clearing, _ = costmap
    _, wait_for, hold = _probe(costmap)

    wait_for("first scan", 100, [(OBSTACLE_X + 0.01, 0.01, 0.1)], marking)
    hold("rescan depth", 100, [(2.0, 0.01, 0.1)], clearing)
    hold("rescan marking", 100, [(OBSTACLE_X + 0.01, 0.01, 0.1)], marking)


def test_objective_publishes_clearing_before_marking() -> None:
    """After every fallible step, the Objective publishes clearing before marking in one Sequence."""
    tree = ET.parse(MARK_OBJECTIVE)
    order = {element: index for index, element in enumerate(tree.iter())}
    parents = {child: parent for parent in tree.iter() for child in parent}
    observations = tree.find(".//Control[@name='PublishObservations']")
    assert (
        observations is not None
    ), f"No PublishObservations Sequence in {MARK_OBJECTIVE}"
    publishers = {}
    for element in observations.iterfind(".//Action[@ID='PublishPointCloud']"):
        publishers[element.get("point_cloud_topic")] = element
        # Only nested Sequences between the shared node and each publisher keep file order as run order.
        ancestor = parents[element]
        while ancestor.get("name") != "PublishObservations":
            assert ancestor.get("ID") == "Sequence", ET.tostring(ancestor)[:80]
            ancestor = parents[ancestor]
        assert ancestor.get("ID") == "Sequence"
    assert set(publishers) == {"/sam3/clearing_points", "/sam3/obstacle_points"}
    first_publish = order[publishers["/sam3/clearing_points"]]
    assert first_publish < order[publishers["/sam3/obstacle_points"]]
    for step in observations.iter():
        if step.tag in ("Action", "SubTree") and step.get("ID") != "PublishPointCloud":
            assert order[step] < first_publish, f"{step.get('ID')} runs after a publish"
