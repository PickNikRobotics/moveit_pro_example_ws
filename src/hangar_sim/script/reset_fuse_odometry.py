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

"""Seed wheel odometry and Fuse from simulation ground truth at startup and on each simulation reset."""

import copy

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.task import Future
from rclpy.time import Time
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from fuse_msgs.srv import SetPose


class ResetFuseOdometry(Node):
    """Reset both odometry sources and wait for a post-reset filtered estimate."""

    def __init__(self):
        super().__init__("reset_fuse_odometry")
        self.truth = None
        self.filtered = None
        self.resetting = False
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_truth, 10)
        self.create_subscription(Odometry, "/odom_filtered", self.on_filtered, 10)
        self.group = ReentrantCallbackGroup()
        self.wheel_reset = self.create_client(
            Trigger, "/wheel_odometry/reset", callback_group=self.group
        )
        self.fuse_reset = self.create_client(
            SetPose, "/state_estimator/set_pose", callback_group=self.group
        )
        self.create_service(Trigger, "~/reset", self.reset, callback_group=self.group)
        # Fuse starts at its configured origin, not the simulated pose, so seed it once both are up.
        self.startup_seed = self.create_timer(
            1.0, self.seed_at_startup, callback_group=self.group
        )
        self.startup_waits = 0

    def on_truth(self, message):
        self.truth = message

    def on_filtered(self, message):
        self.filtered = message

    async def tick(self):
        future = Future()
        timer = self.create_timer(
            0.05, lambda: future.set_result(True) if not future.done() else None
        )
        try:
            await future
        finally:
            self.destroy_timer(timer)

    async def seed_at_startup(self):
        if self.startup_seed is None or self.resetting:
            return
        if self.truth is None or self.filtered is None:
            self.startup_waits += 1
            if self.startup_waits % 10 == 0:
                self.get_logger().warning(
                    "Startup odometry seed is still waiting for /ground_truth/odom and /odom_filtered. "
                    "Check that MuJoCo and the Fuse state_estimator are running."
                )
            return
        success, message = await self.reset_odometry()
        if not success:
            self.get_logger().warning(f"Startup odometry seed will retry: {message}")
            return
        if self.cancel_startup_seed():
            self.get_logger().info(
                "Seeded wheel odometry and Fuse from simulation ground truth."
            )

    def cancel_startup_seed(self):
        if self.startup_seed is None:
            return False
        self.destroy_timer(self.startup_seed)
        self.startup_seed = None
        return True

    async def reset(self, request, response):
        # Let an in-progress startup seed finish rather than failing the caller's reset.
        wait_until = self.get_clock().now().nanoseconds + 1_000_000_000
        while self.resetting and self.get_clock().now().nanoseconds < wait_until:
            await self.tick()
        response.success, response.message = await self.reset_odometry()
        if response.success:
            # A later startup seed would shift odometry under motion the caller has resumed.
            self.cancel_startup_seed()
        return response

    async def reset_odometry(self):
        if self.resetting:
            return (
                False,
                "An odometry reset is already running. Wait for it to finish.",
            )
        if (
            self.truth is None
            or abs(
                (
                    self.get_clock().now() - Time.from_msg(self.truth.header.stamp)
                ).nanoseconds
            )
            > 500_000_000
        ):
            return (
                False,
                "Fresh simulation ground truth is unavailable. Check /ground_truth/odom and retry.",
            )
        if (
            not self.wheel_reset.service_is_ready()
            or not self.fuse_reset.service_is_ready()
        ):
            return (
                False,
                "Wheel odometry or Fuse reset service is unavailable. Check both nodes and retry.",
            )
        self.resetting = True
        try:
            deadline = self.get_clock().now().nanoseconds + 10_000_000_000
            wheel_future = self.wheel_reset.call_async(Trigger.Request())
            while (
                not wheel_future.done()
                and self.get_clock().now().nanoseconds < deadline
            ):
                await self.tick()
            if not wheel_future.done():
                self.wheel_reset.remove_pending_request(wheel_future)
            if not wheel_future.done() or not wheel_future.result().success:
                return (
                    False,
                    "Wheel odometry reset failed or timed out. Check /wheel_odometry/reset before navigating.",
                )
            pose_request = SetPose.Request()
            truth = copy.deepcopy(self.truth)
            pose_request.pose.header = truth.header
            pose_request.pose.header.frame_id = "odom"
            pose_request.pose.pose = truth.pose
            for index in (0, 7):
                pose_request.pose.pose.covariance[index] = 0.0025
            for index in (14, 21, 28):
                pose_request.pose.pose.covariance[index] = 0.000001
            pose_request.pose.pose.covariance[35] = 0.003
            future = self.fuse_reset.call_async(pose_request)
            while not future.done() and self.get_clock().now().nanoseconds < deadline:
                await self.tick()
            if not future.done():
                self.fuse_reset.remove_pending_request(future)
            if not future.done() or not future.result().success:
                return (
                    False,
                    "Fuse reset failed or timed out. Check /state_estimator/set_pose before navigating.",
                )
            # Fuse replies after applying the pose, so only a later estimate reflects it.
            reset_stamp = self.get_clock().now().nanoseconds
            self.filtered = None
            while self.get_clock().now().nanoseconds < deadline:
                if (
                    self.filtered is not None
                    and Time.from_msg(self.filtered.header.stamp).nanoseconds
                    > reset_stamp
                ):
                    return (
                        True,
                        "Wheel odometry and Fuse reset; a new filtered estimate is available.",
                    )
                await self.tick()
            return (
                False,
                "No post-reset Fuse estimate arrived. Check /odom_filtered before navigating.",
            )
        finally:
            self.resetting = False


def main():
    rclpy.init()
    node = ResetFuseOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
