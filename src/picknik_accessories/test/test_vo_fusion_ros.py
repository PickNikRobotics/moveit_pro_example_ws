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

"""Conditional companion-generated config through installed Fuse and Core over DDS.

Synthetic source-stamped gravity and a fixed physical mounting fixture are not
simulator truth or a deployment IMU independence/calibration claim.
"""

import math
import os
from pathlib import Path
import subprocess
import time

import pytest
from vo_test_process import stop_process_group
import yaml

from picknik_accessories.visual_odometry import configure, dump_parameters


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
@pytest.mark.parametrize("failure", ["unknown_noise", "stale", "invalid_rotation"])
def test_conditional_increment_reaches_installed_fuse(
    package, failure, tmp_path, monkeypatch
):
    from ament_index_python.packages import (
        get_package_share_directory,
        PackageNotFoundError,
    )

    try:
        share = Path(get_package_share_directory("moveit_pro_nav_ros"))
    except PackageNotFoundError:
        pytest.skip(
            "installed managed Core is unavailable; no positive fusion qualification"
        )
    if not (share / "visual_odometry_plugins.xml").is_file():
        pytest.skip(
            "installed Core predates managed sensor; no positive fusion qualification"
        )
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from moveit_pro_nav_msgs.msg import VisualOdometryAdmission, VisualOdometryIncrement
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from tf2_ros import StaticTransformBroadcaster

    root = Path(__file__).parents[2] / package / "config"
    baseline = yaml.safe_load((root / "fuse/fuse.yaml").read_text())
    settings = yaml.safe_load((root / "visual_odometry.yaml").read_text())
    settings["mode"] = "optional"
    settings["runtime"]["bundle_manifest"] = "/fixture/no-model-inference/manifest.yaml"
    settings["isolation"].update(
        cpu_affinity="1",
        address_space_limit_mb=2048,
        maximum_process_rss_mb=1024,
        resource_budget_verified=True,
    )
    profile = {
        "sensor": {
            "exact_extrinsic": True,
            "extrinsic_provenance": "conditional CPU fixed mounting fixture",
            "independent_measurement_profile": True,
            "maximum_linear_velocity": 2.0,
            "maximum_angular_velocity": 2.0,
            "attitude_topic": "/fixture/independent_gravity",
            "attitude_world_frame": "fixture_gravity",
            "attitude_provenance": "conditional synthetic independently sampled gravity attitude",
            "independent_attitude_profile": True,
        },
        "observation_noise": {
            "stddev_px": 0.05,
            "provenance": "conditional CPU independent Gaussian pixels, exact calibration",
        },
    }
    decision = configure(baseline, settings, profile, {0, 1})
    assert "visual_odometry" in decision.estimator["state_estimator"]["ros__parameters"]
    path = tmp_path / "conditional-fuse.yaml"
    path.write_text(dump_parameters(decision.estimator))
    output = tmp_path / "fuse.log"
    domain = int(os.environ.get("ROS_DOMAIN_ID", "161")) + (
        ("unknown_noise", "stale", "invalid_rotation").index(failure) * 2
        + ("lunar_sim", "hangar_sim").index(package)
    )
    monkeypatch.setenv("ROS_DOMAIN_ID", str(domain))
    rclpy.init(domain_id=domain)
    node = rclpy.create_node("conditional_vo_fixture")
    parameters = baseline["state_estimator"]["ros__parameters"]
    base = parameters["filtered_publisher"]["base_link_frame_id"]
    camera = settings["runtime"]["camera_frame"]
    wheels = node.create_publisher(
        Odometry, parameters["wheel_odom_sensor"]["topic"], 10
    )
    imus = node.create_publisher(Imu, parameters["imu_sensor"]["topic"], 10)
    attitudes = node.create_publisher(Odometry, "/fixture/independent_gravity", 32)
    increments = node.create_publisher(
        VisualOdometryIncrement, settings["sensor"]["topic"], 2
    )
    admitted = []
    filtered = []
    subscriptions = [
        node.create_subscription(
            VisualOdometryAdmission,
            settings["sensor"]["admission_topic"],
            admitted.append,
            10,
        ),
        node.create_subscription(Odometry, "/odom_filtered", filtered.append, 100),
    ]
    broadcaster = StaticTransformBroadcaster(node)
    mount = TransformStamped()
    physical = settings["sensor"]["physical_base_frame"]
    # No estimator -> physical-body TF is provided by this conditional fixture.
    mount.header.frame_id = physical
    mount.child_frame_id = camera
    mount.transform.translation.x = -0.3253 if package == "lunar_sim" else 0.45
    mount.transform.translation.y = 0.0375
    mount.transform.translation.z = 0.8164193 if package == "lunar_sim" else 0.55
    # Optical -> base: x right=-baseY, y down=-baseZ, z forward=baseX.
    mount.transform.rotation.x = -0.5
    mount.transform.rotation.y = 0.5
    mount.transform.rotation.z = -0.5
    mount.transform.rotation.w = 0.5
    broadcaster.sendTransform(mount)
    pending = []
    capture_edges = set()
    invalid_stamps = set()
    with output.open("w") as log:
        process = subprocess.Popen(
            [
                "ros2",
                "run",
                "fuse_optimizers",
                "fixed_lag_smoother_node",
                "--ros-args",
                "-r",
                "__node:=state_estimator",
                "--params-file",
                str(path),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            start = time.monotonic()
            previous = None
            phase = "qualifying"
            phase_started = start
            filtered_at_rejection = 0
            recovered = False
            recovery_start_ns = None
            while time.monotonic() - start < 15 and not recovered:
                assert process.poll() is None, output.read_text()
                now = node.get_clock().now()
                stamp = now.to_msg()
                elapsed = time.monotonic() - start
                wheel = Odometry()
                wheel.header.stamp = stamp
                wheel.header.frame_id = "odom"
                wheel.child_frame_id = base
                wheel.pose.pose.orientation.w = 1.0
                wheel.pose.pose.position.x = 0.3 * elapsed
                wheel.twist.twist.linear.x = 0.3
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
                attitude = Odometry()
                attitude.header.stamp = stamp
                attitude.header.frame_id = "fixture_gravity"
                attitude.child_frame_id = physical
                attitude.pose.pose.orientation.w = math.cos(math.pi / 12)
                attitude.pose.pose.orientation.y = math.sin(math.pi / 12)
                for index in (21, 28, 35):
                    attitude.pose.covariance[index] = 1e-8
                attitudes.publish(attitude)
                # Disjoint pairs of actual baseline capture stamps, not optimizer arrival stamps.
                if previous is None:
                    previous = now
                else:
                    increment = VisualOdometryIncrement()
                    increment.previous_stamp = previous.to_msg()
                    increment.stamp = stamp
                    increment.camera_frame = camera
                    increment.session_id = "conditional_companion_session"
                    increment.continuity = 0
                    # Construct M^-1 D^-1 M for a pitched full-xyz body increment.
                    # Optical x is -bodyY, so inverse body pitch is +opticalX.
                    interval = (now.nanoseconds - previous.nanoseconds) / 1e9
                    pitch = 0.5 * interval
                    dx, dz = 0.3 * interval, 0.12 * interval
                    cosine, sine = math.cos(pitch), math.sin(pitch)
                    mx = mount.transform.translation.x
                    mz = mount.transform.translation.z
                    tx = cosine * (mx - dx) - sine * (mz - dz) - mx
                    tz = sine * (mx - dx) + cosine * (mz - dz) - mz
                    increment.current_from_previous.rotation.w = math.cos(pitch / 2)
                    increment.current_from_previous.rotation.x = math.sin(pitch / 2)
                    increment.current_from_previous.translation.x = 0.0
                    increment.current_from_previous.translation.y = -tz
                    increment.current_from_previous.translation.z = tx
                    increment.rectified_from_physical = [
                        1.0,
                        0.0,
                        0.0,
                        0.0,
                        1.0,
                        0.0,
                        0.0,
                        0.0,
                        1.0,
                    ]
                    for index in (0, 7, 14, 21, 28, 35):
                        increment.covariance[index] = 1e-6
                    increment.noise_provenance = profile["observation_noise"][
                        "provenance"
                    ]
                    if phase == "rejecting":
                        if failure == "unknown_noise":
                            increment.noise_provenance = ""
                        elif failure == "stale":
                            for endpoint in (increment.previous_stamp, increment.stamp):
                                endpoint.sec -= 2
                        else:
                            increment.current_from_previous.rotation.w = 0.0
                            increment.current_from_previous.rotation.x = 0.0
                        invalid_stamps.add(
                            increment.stamp.sec * 10**9 + increment.stamp.nanosec
                        )
                    else:
                        capture_edges.add((previous.nanoseconds, now.nanoseconds, 0))
                    pending.append((now.nanoseconds, increment))
                    previous = None
                rclpy.spin_once(node, timeout_sec=0.04)
                newest = max(
                    (
                        item.header.stamp.sec * 10**9 + item.header.stamp.nanosec
                        for item in filtered
                    ),
                    default=0,
                )
                current = node.get_clock().now().nanoseconds
                pending = [
                    (ns, item) for ns, item in pending if current - ns < 180_000_000
                ]
                for ns, item in pending:
                    if ns <= newest:
                        increments.publish(item)
                if phase == "qualifying" and admitted:
                    phase = "rejecting"
                    phase_started = time.monotonic()
                    filtered_at_rejection = len(filtered)
                    pending.clear()
                    previous = None
                elif phase == "rejecting":
                    assert not any(
                        feedback.stamp.sec * 10**9 + feedback.stamp.nanosec
                        in invalid_stamps
                        for feedback in admitted
                    ), "ineligible VO reached optimized graph without any manual control"
                    if time.monotonic() - phase_started > 1.2:
                        assert len(invalid_stamps) >= 3
                        assert len(filtered) > filtered_at_rejection + 5
                        phase = "recovering"
                        recovery_start_ns = current
                        pending.clear()
                        previous = None
                elif phase == "recovering":
                    recovered = any(
                        feedback.stamp.sec * 10**9 + feedback.stamp.nanosec
                        > recovery_start_ns
                        for feedback in admitted
                    )
            assert recovered, output.read_text()
            for feedback in admitted:
                assert feedback.session_id == "conditional_companion_session"
                assert (
                    feedback.previous_stamp.sec * 10**9
                    + feedback.previous_stamp.nanosec,
                    feedback.stamp.sec * 10**9 + feedback.stamp.nanosec,
                    feedback.continuity,
                ) in capture_edges
            assert filtered
            assert math.isfinite(filtered[-1].pose.pose.position.x)
        finally:
            try:
                stop_process_group(process)
            finally:
                for subscription in subscriptions:
                    node.destroy_subscription(subscription)
                node.destroy_node()
                rclpy.shutdown()
