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

"""Installed Core service failures without models; conditional CPU scope only."""

import os
from pathlib import Path
import subprocess

import pytest
from vo_test_process import stop_process_group

from picknik_accessories.visual_odometry import dump_parameters


@pytest.mark.parametrize("mode", ["disabled", "observational", "optional", "required"])
def test_managed_control_without_models(mode, tmp_path, monkeypatch):
    from ament_index_python.packages import (
        get_package_share_directory,
        PackageNotFoundError,
    )

    try:
        share = Path(get_package_share_directory("moveit_pro_nav_ros"))
    except PackageNotFoundError:
        pytest.skip("installed managed Core unavailable; control path not qualified")
    if not (share / "visual_odometry_plugins.xml").is_file():
        pytest.skip(
            "installed Core predates managed runtime; control path not qualified"
        )
    import rclpy
    from moveit_pro_nav_msgs.srv import ControlStereoVisualOdometry

    parameters = {
        "stereo_visual_odometry": {
            "ros__parameters": {
                "fusion_mode": mode,
                "autostart": mode in ("optional", "required"),
                "bundle_manifest": str(tmp_path / "absent-manifest.yaml"),
                "device": "cpu",
                "observation_noise_stddev_px": 0.0,
                "observation_noise_provenance": "",
                "fusion_resource_budget_verified": True,
                "fusion_maximum_process_rss_mb": 512,
            }
        }
    }
    path = tmp_path / "runtime.yaml"
    path.write_text(dump_parameters(parameters))
    output = tmp_path / "component.log"
    # A fresh domain per mode avoids discovery of a just-retired service participant.
    domain = int(os.environ.get("ROS_DOMAIN_ID", "170")) + (
        "disabled",
        "observational",
        "optional",
        "required",
    ).index(mode)
    monkeypatch.setenv("ROS_DOMAIN_ID", str(domain))
    rclpy.init(domain_id=domain)
    node = rclpy.create_node("vo_control_cpu_fixture")
    client = node.create_client(
        ControlStereoVisualOdometry, "/stereo_visual_odometry/control"
    )
    with output.open("w") as log:
        process = subprocess.Popen(
            [
                "ros2",
                "launch",
                "moveit_pro_nav_ros",
                "stereo_visual_odometry.launch.py",
                f"vo_parameters_file:={path}",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            assert client.wait_for_service(timeout_sec=10), output.read_text()

            def call(command):
                request = ControlStereoVisualOdometry.Request()
                request.command = command
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                assert future.done(), output.read_text()
                return future.result()

            started = call(1)
            if mode == "required":
                assert not started.success
            assert started.runtime_state != started.RUNNING
            assert started.tracking_state != "tracking"
            status = call(4)
            if mode == "required":
                assert not status.success
            # RESET must not turn missing prerequisites into a qualified session.
            call(2)
            assert call(4).tracking_state != "tracking"
            assert call(3).success
            retry = call(1)
            if mode == "required":
                assert not retry.success
            assert retry.runtime_state != retry.RUNNING
            assert call(3).success
        finally:
            try:
                stop_process_group(process)
            finally:
                node.destroy_node()
                rclpy.shutdown()
