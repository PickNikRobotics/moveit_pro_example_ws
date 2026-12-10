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

"""Real installed Fuse CPU replay with VO absent; never starts a simulator."""

import math
import os
from pathlib import Path
import subprocess
import sys
import time

import pytest
from test_visual_odometry import synthetic_profile
from vo_test_process import stop_process_group
import yaml

from picknik_accessories.visual_odometry import dump_parameters


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
@pytest.mark.parametrize("mode", ["disabled", "observational", "optional", "required"])
@pytest.mark.parametrize("failure", ["unconfigured", "absent_model", "unknown_profile"])
def test_installed_fuse_moves_without_vo(package, mode, failure, tmp_path, monkeypatch):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu

    root = Path(__file__).parents[2] / package / "config"
    baseline = yaml.safe_load((root / "fuse/fuse.yaml").read_text())
    settings = yaml.safe_load((root / "visual_odometry.yaml").read_text())
    settings["mode"] = mode
    if failure != "unconfigured":
        messages = pytest.importorskip(
            "moveit_pro_nav_msgs.msg",
            reason="paired Core messages unavailable; automatic producer path not qualified",
        )
        if not hasattr(messages, "VisualOdometryAdmission"):
            pytest.skip(
                "paired Core admission message unavailable; automatic producer path not qualified"
            )
        cpus = sorted(os.sched_getaffinity(0))
        if len(cpus) < 2:
            pytest.skip("bounded producer fixture requires a separate baseline CPU")
        settings["runtime"]["bundle_manifest"] = str(tmp_path / "absent-manifest.yaml")
        settings["isolation"].update(
            cpu_affinity=str(cpus[-1]),
            address_space_limit_mb=6144,
            maximum_process_rss_mb=2048,
            resource_budget_verified=True,
        )
        settings["bounds"].update(fusion_startup_ms=800, fusion_qualification_ms=100)
    path = tmp_path / "settings.yaml"
    path.write_text(dump_parameters(settings))
    monkeypatch.setenv(f"{package.upper()}_VO_SETTINGS", str(path))
    monkeypatch.delenv(f"{package.upper()}_VO_PROFILE", raising=False)
    if failure == "absent_model":
        profile = tmp_path / "profile.yaml"
        profile.write_text(dump_parameters(synthetic_profile()))
        monkeypatch.setenv(f"{package.upper()}_VO_PROFILE", str(profile))
    domain = (
        int(os.environ.get("ROS_DOMAIN_ID", "150"))
        + ("unconfigured", "absent_model", "unknown_profile").index(failure) * 8
        + ("disabled", "observational", "optional", "required").index(mode) * 2
        + ("lunar_sim", "hangar_sim").index(package)
    )
    monkeypatch.setenv("ROS_DOMAIN_ID", str(domain))
    output = tmp_path / "fuse.log"
    rclpy.init(domain_id=domain)
    node = rclpy.create_node("vo_absent_cpu_fixture")
    params = baseline["state_estimator"]["ros__parameters"]
    base = params["filtered_publisher"]["base_link_frame_id"]
    wheel_topic = params["wheel_odom_sensor"]["topic"]
    wheels = node.create_publisher(Odometry, wheel_topic, 10)
    imus = node.create_publisher(Imu, params["imu_sensor"]["topic"], 10)
    received = []
    subscription = node.create_subscription(
        Odometry, "/odom_filtered", received.append, 100
    )
    admitted, increments, diagnostics = [], [], []
    vo_subscriptions = []
    if failure != "unconfigured":
        vo_subscriptions = [
            node.create_subscription(
                messages.VisualOdometryAdmission,
                settings["sensor"]["admission_topic"],
                admitted.append,
                10,
            ),
            node.create_subscription(
                messages.VisualOdometryIncrement,
                settings["sensor"]["topic"],
                increments.append,
                10,
            ),
            node.create_subscription(
                DiagnosticArray,
                "/stereo_visual_odometry/diagnostics",
                diagnostics.append,
                10,
            ),
        ]
    with output.open("w") as log:
        process = subprocess.Popen(
            [
                sys.executable,
                str(Path(__file__).with_name("vo_baseline_launch.py")),
                package,
                str(root.parent),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            start = time.monotonic()
            deadline = start + 12
            while time.monotonic() < deadline:
                assert process.poll() is None, output.read_text()
                stamp = node.get_clock().now().to_msg()
                elapsed = time.monotonic() - start
                wheel = Odometry()
                wheel.header.stamp = stamp
                wheel.header.frame_id = "odom"
                wheel.child_frame_id = base
                wheel.pose.pose.orientation.w = 1.0
                wheel.pose.pose.position.x = 0.15 * elapsed
                wheel.twist.twist.linear.x = 0.15
                for index in (0, 7, 14, 21, 28, 35):
                    wheel.pose.covariance[index] = 0.01
                    wheel.twist.covariance[index] = 0.01
                imu = Imu()
                imu.header.stamp = stamp
                imu.header.frame_id = base
                imu.orientation.w = 1.0
                imu.linear_acceleration.z = 9.80665
                for index in (0, 4, 8):
                    imu.orientation_covariance[index] = 0.001
                    imu.angular_velocity_covariance[index] = 0.001
                    imu.linear_acceleration_covariance[index] = 1.0
                wheels.publish(wheel)
                imus.publish(imu)
                rclpy.spin_once(node, timeout_sec=0.02)
                needs_diagnostic = (
                    mode in ("optional", "required") and failure != "unconfigured"
                )
                automatic_failure = any(
                    status.name == "visual_odometry_fusion"
                    and {value.key: value.value for value in status.values}.get(
                        "inference_allowed"
                    )
                    == "false"
                    for array in diagnostics
                    for status in array.status
                )
                if (
                    len(received) >= 10
                    and received[-1].pose.pose.position.x > 0.3
                    and (not needs_diagnostic or automatic_failure)
                ):
                    break
            assert len(received) >= 10, output.read_text()
            x = received[-1].pose.pose.position.x
            assert math.isfinite(x)
            assert x > 0.3, (x, output.read_text())
            assert received[-1].header.stamp.sec > 0
            assert received[-1].child_frame_id == base
            assert not admitted
            assert not increments
            if mode in ("optional", "required") and failure != "unconfigured":
                statuses = [
                    status
                    for array in diagnostics
                    for status in array.status
                    if status.name == "visual_odometry_fusion"
                ]
                assert statuses, output.read_text()
                values = {value.key: value.value for value in statuses[-1].values}
                assert values["vo_ready"] == "false"
                assert values["inference_allowed"] == "false"
                assert (
                    values["baseline_fallback_allowed"]
                    == str(mode == "optional").lower()
                )
        finally:
            try:
                stop_process_group(process)
            finally:
                for vo_subscription in vo_subscriptions:
                    node.destroy_subscription(vo_subscription)
                node.destroy_subscription(subscription)
                node.destroy_node()
                rclpy.shutdown()
