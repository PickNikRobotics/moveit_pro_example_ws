#!/usr/bin/env python3
# Copyright 2026 PickNik Inc.
# SPDX-License-Identifier: BSD-3-Clause

"""Coordinate wheel-odometry and Fuse resets for the simulation reset Objective."""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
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

    async def reset(self, request, response):
        if self.resetting:
            response.message = (
                "An odometry reset is already running. Wait for it to finish."
            )
            return response
        if (
            self.truth is None
            or abs(
                (
                    self.get_clock().now() - Time.from_msg(self.truth.header.stamp)
                ).nanoseconds
            )
            > 500_000_000
        ):
            response.message = "Fresh simulation ground truth is unavailable. Check /ground_truth/odom and retry."
            return response
        if (
            not self.wheel_reset.service_is_ready()
            or not self.fuse_reset.service_is_ready()
        ):
            response.message = "Wheel odometry or Fuse reset service is unavailable. Check both nodes and retry."
            return response
        self.resetting = True
        try:
            deadline = self.get_clock().now().nanoseconds + 10_000_000_000
            wheel_future = self.wheel_reset.call_async(Trigger.Request())
            while (
                not wheel_future.done()
                and self.get_clock().now().nanoseconds < deadline
            ):
                await self.tick()
            if not wheel_future.done() or not wheel_future.result().success:
                response.message = "Wheel odometry reset failed or timed out. Check /wheel_odometry/reset before navigating."
                return response
            pose_request = SetPose.Request()
            pose_request.pose.header = self.truth.header
            pose_request.pose.header.frame_id = "odom"
            pose_request.pose.pose = self.truth.pose
            for index in (0, 7):
                pose_request.pose.pose.covariance[index] = 0.0025
            for index in (14, 21, 28):
                pose_request.pose.pose.covariance[index] = 0.000001
            pose_request.pose.pose.covariance[35] = 0.003
            reset_stamp = self.get_clock().now().nanoseconds
            future = self.fuse_reset.call_async(pose_request)
            while not future.done() and self.get_clock().now().nanoseconds < deadline:
                await self.tick()
            if not future.done() or not future.result().success:
                response.message = "Fuse reset failed or timed out. Check /state_estimator/set_pose before navigating."
                return response
            while self.get_clock().now().nanoseconds < deadline:
                if (
                    self.filtered is not None
                    and Time.from_msg(self.filtered.header.stamp).nanoseconds
                    > reset_stamp
                ):
                    response.success = True
                    response.message = "Wheel odometry and Fuse reset; a new filtered estimate is available."
                    return response
                await self.tick()
            response.message = "No post-reset Fuse estimate arrived. Check /odom_filtered before navigating."
            return response
        finally:
            self.resetting = False


def main():
    rclpy.init()
    node = ResetFuseOdometry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
