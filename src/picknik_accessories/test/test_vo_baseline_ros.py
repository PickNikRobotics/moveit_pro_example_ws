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
from vo_test_process import stop_process_group
import yaml

from picknik_accessories.visual_odometry import dump_parameters


@pytest.mark.parametrize("package", ["lunar_sim", "hangar_sim"])
@pytest.mark.parametrize("mode", ["disabled", "optional", "required"])
def test_installed_fuse_moves_without_vo(package, mode, tmp_path, monkeypatch):
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu

    root = Path(__file__).parents[2] / package / "config"
    baseline = yaml.safe_load((root / "fuse/fuse.yaml").read_text())
    settings = yaml.safe_load((root / "visual_odometry.yaml").read_text())
    settings["mode"] = mode
    path = tmp_path / "settings.yaml"
    path.write_text(dump_parameters(settings))
    monkeypatch.setenv(f"{package.upper()}_VO_SETTINGS", str(path))
    monkeypatch.delenv(f"{package.upper()}_VO_PROFILE", raising=False)
    domain = (
        int(os.environ.get("ROS_DOMAIN_ID", "150"))
        + ("disabled", "optional", "required").index(mode) * 2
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
                if len(received) >= 10 and received[-1].pose.pose.position.x > 0.3:
                    break
            assert len(received) >= 10, output.read_text()
            x = received[-1].pose.pose.position.x
            assert math.isfinite(x) and x > 0.3, (x, output.read_text())
            assert received[-1].header.stamp.sec > 0
            assert received[-1].child_frame_id == base
        finally:
            stop_process_group(process)
            node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()
