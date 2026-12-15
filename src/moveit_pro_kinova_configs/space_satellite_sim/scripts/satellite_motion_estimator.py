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

"""Estimates the satellite target frame's pose and twist from AprilTag detections, and publishes it as odometry.

apriltag_ros publishes each detection as a `<camera>_optical_frame -> satellite_tag_<id>[_wrist]` transform, and static
transforms place `target_frame_<tag>` at the common target point from each tag. So each detection on /tf gives a pose
of the target in `world` at the detection's stamp.

The satellite floats free: it drifts at constant velocity in world and spins at constant angular velocity about its
body. The filter tracks exactly that, in two parts:
- position: a linear Kalman filter on world position and world velocity;
- orientation: an error-state Kalman filter on a quaternion and body angular velocity, which has no singularity.
Measurements whose Mahalanobis distance exceeds `gate` are dropped (AprilTag orientation flips). After
`max_rejections` drops in a row the filter restarts from the next measurement, since the satellite was moved (e.g. by a
keyframe reset); a detection stamped more than `max_stamp_regression` seconds before the filter's own stamp (sim time
reset, bag replay) counts as a drop too, while smaller regressions from two interleaved cameras are just discarded. The estimate is predicted to the current time and published at `publish_rate` as nav_msgs/Odometry,
with the twist in the target frame.
"""

import os

# The filter multiplies tiny matrices; a multi-threaded BLAS would only spin idle worker threads on every core.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

import numpy as np  # noqa: E402
import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener


def quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    )


def quat_conjugate(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def quat_exp(rotation_vector):
    angle = np.linalg.norm(rotation_vector)
    if angle < 1e-12:
        return np.array([*(0.5 * rotation_vector), 1.0]) / np.sqrt(
            1.0 + 0.25 * angle * angle
        )
    axis = rotation_vector / angle
    return np.array([*(np.sin(angle / 2) * axis), np.cos(angle / 2)])


def quat_log(q):
    q = q if q[3] >= 0 else -q  # shortest rotation
    sin_half = np.linalg.norm(q[:3])
    if sin_half < 1e-12:
        return 2.0 * q[:3]
    return 2.0 * np.arctan2(sin_half, q[3]) * q[:3] / sin_half


def quat_to_matrix(q):
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class ConstantVelocityFilter:
    """Free-body constant-velocity filter: world position/velocity plus quaternion/body angular velocity."""

    def __init__(
        self,
        acceleration_noise,
        angular_acceleration_noise,
        gate,
        max_rejections,
        max_stamp_regression,
    ):
        self.acceleration_noise = acceleration_noise
        self.angular_acceleration_noise = angular_acceleration_noise
        self.gate = gate
        self.max_rejections = max_rejections
        self.max_stamp_regression = max_stamp_regression
        self.stamp = None
        self.rejections = 0

    def reset(
        self, stamp, position, orientation, position_variance, orientation_variance
    ):
        self.stamp = stamp
        self.position = np.array(position)
        self.velocity = np.zeros(3)
        self.orientation = np.array(orientation)
        self.angular_velocity = np.zeros(3)
        # Velocities start unknown; large variance lets the first few measurements set them.
        self.translation_covariance = np.diag([position_variance] * 3 + [1.0] * 3)
        self.rotation_covariance = np.diag([orientation_variance] * 3 + [1.0] * 3)
        self.rejections = 0

    def predicted(self, dt):
        """Returns (position, velocity, orientation, angular velocity) predicted dt seconds ahead, without updating."""
        return (
            self.position + self.velocity * dt,
            self.velocity,
            quat_multiply(self.orientation, quat_exp(self.angular_velocity * dt)),
            self.angular_velocity,
        )

    def _predict(self, dt):
        self.position, self.velocity, self.orientation, self.angular_velocity = (
            self.predicted(dt)
        )
        # White-acceleration process noise for a position/velocity pair, per axis.
        q = np.array([[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]])
        f = np.block([[np.eye(3), dt * np.eye(3)], [np.zeros((3, 3)), np.eye(3)]])
        self.translation_covariance = (
            f @ self.translation_covariance @ f.T
            + np.kron(q, np.eye(3)) * self.acceleration_noise
        )
        # Error-state rotation: the body-frame attitude error rotates by -omega*dt and integrates the rate error.
        f_rot = np.block(
            [
                [quat_to_matrix(quat_exp(-self.angular_velocity * dt)), dt * np.eye(3)],
                [np.zeros((3, 3)), np.eye(3)],
            ]
        )
        self.rotation_covariance = (
            f_rot @ self.rotation_covariance @ f_rot.T
            + np.kron(q, np.eye(3)) * self.angular_acceleration_noise
        )

    def _reject(
        self, stamp, position, orientation, position_variance, orientation_variance
    ):
        self.rejections += 1
        if self.rejections >= self.max_rejections:
            self.reset(
                stamp, position, orientation, position_variance, orientation_variance
            )
            return "reset"
        return "rejected"

    def update(
        self, stamp, position, orientation, position_variance, orientation_variance
    ):
        """Fuses one pose measurement. Returns 'reset', 'accepted', 'rejected' or 'stale'."""
        if self.stamp is None:
            self.reset(
                stamp, position, orientation, position_variance, orientation_variance
            )
            return "reset"
        dt = stamp - self.stamp
        if dt < 0:
            if dt >= -self.max_stamp_regression:
                return "stale"
            return self._reject(
                stamp, position, orientation, position_variance, orientation_variance
            )
        h = np.hstack([np.eye(3), np.zeros((3, 3))])
        # Gate on the predicted state, then commit the prediction only for accepted measurements.
        saved = (
            self.position,
            self.velocity,
            self.orientation,
            self.angular_velocity,
            self.translation_covariance,
            self.rotation_covariance,
        )
        self._predict(dt)
        position_residual = np.array(position) - self.position
        rotation_residual = quat_log(
            quat_multiply(quat_conjugate(self.orientation), orientation)
        )
        s_translation = (
            h @ self.translation_covariance @ h.T + position_variance * np.eye(3)
        )
        s_rotation = h @ self.rotation_covariance @ h.T + orientation_variance * np.eye(
            3
        )
        distance = position_residual @ np.linalg.solve(
            s_translation, position_residual
        ) + rotation_residual @ np.linalg.solve(s_rotation, rotation_residual)
        if distance > self.gate:
            (
                self.position,
                self.velocity,
                self.orientation,
                self.angular_velocity,
                self.translation_covariance,
                self.rotation_covariance,
            ) = saved
            return self._reject(
                stamp, position, orientation, position_variance, orientation_variance
            )
        self.rejections = 0
        self.stamp = stamp
        k = self.translation_covariance @ h.T @ np.linalg.inv(s_translation)
        correction = k @ position_residual
        self.position = self.position + correction[:3]
        self.velocity = self.velocity + correction[3:]
        self.translation_covariance = (np.eye(6) - k @ h) @ self.translation_covariance
        self.translation_covariance = 0.5 * (
            self.translation_covariance + self.translation_covariance.T
        )
        k = self.rotation_covariance @ h.T @ np.linalg.inv(s_rotation)
        correction = k @ rotation_residual
        self.orientation = quat_multiply(self.orientation, quat_exp(correction[:3]))
        self.orientation /= np.linalg.norm(self.orientation)
        self.angular_velocity = self.angular_velocity + correction[3:]
        self.rotation_covariance = (np.eye(6) - k @ h) @ self.rotation_covariance
        self.rotation_covariance = 0.5 * (
            self.rotation_covariance + self.rotation_covariance.T
        )
        return "accepted"


class SatelliteMotionEstimator(Node):
    def __init__(self):
        super().__init__("satellite_motion_estimator")
        self.world_frame = self.declare_parameter("world_frame", "world").value
        self.target_frame = self.declare_parameter("target_frame", "target_frame").value
        self.target_prefix = self.declare_parameter(
            "target_frame_prefix", "target_frame_"
        ).value
        self.tag_prefix = self.declare_parameter(
            "tag_frame_prefix", "satellite_tag_"
        ).value
        cameras = self.declare_parameter(
            "camera_frames",
            ["servicer_camera_optical_frame", "wrist_camera_optical_frame"],
        ).value
        # Per camera: position variance (m^2) and orientation variance (rad^2) of one detection.
        position_variances = self.declare_parameter(
            "position_variances", [1.0e-6, 4.0e-6]
        ).value
        orientation_variances = self.declare_parameter(
            "orientation_variances", [1.0e-4, 4.0e-4]
        ).value
        if not len(cameras) == len(position_variances) == len(orientation_variances):
            raise ValueError(
                "camera_frames and the variance lists need the same length"
            )
        self.variances_by_camera = {
            c: (p, o)
            for c, p, o in zip(cameras, position_variances, orientation_variances)
        }
        self.filter = ConstantVelocityFilter(
            acceleration_noise=self.declare_parameter(
                "acceleration_noise", 1.0e-6
            ).value,
            angular_acceleration_noise=self.declare_parameter(
                "angular_acceleration_noise", 1.0e-6
            ).value,
            # Chi-square 99.9% for 6 degrees of freedom.
            gate=self.declare_parameter("gate", 22.5).value,
            max_rejections=self.declare_parameter("max_rejections", 5).value,
            max_stamp_regression=self.declare_parameter(
                "max_stamp_regression", 0.5
            ).value,
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(Odometry, "odom_filtered", 10)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 100)
        self.create_timer(
            1.0 / self.declare_parameter("publish_rate", 100.0).value, self.publish
        )

    def on_tf(self, msg):
        for detection in msg.transforms:
            variances = self.variances_by_camera.get(detection.header.frame_id)
            if variances is None or not detection.child_frame_id.startswith(
                self.tag_prefix
            ):
                continue
            # The listener may not have stored this message yet, and waiting here would block it, so add the
            # detection to the buffer first and look up without a timeout.
            self.tf_buffer.set_transform(detection, "satellite_motion_estimator")
            try:
                pose = self.tf_buffer.lookup_transform(
                    self.world_frame,
                    self.target_prefix + detection.child_frame_id,
                    Time.from_msg(detection.header.stamp),
                )
            except TransformException as error:
                self.get_logger().warn(
                    f"Skipping {detection.child_frame_id}: {error}",
                    throttle_duration_sec=2.0,
                )
                continue
            t, r = pose.transform.translation, pose.transform.rotation
            result = self.filter.update(
                Time.from_msg(detection.header.stamp).nanoseconds * 1e-9,
                [t.x, t.y, t.z],
                np.array([r.x, r.y, r.z, r.w]),
                *variances,
            )
            if result in ("rejected", "reset"):
                self.get_logger().info(
                    f"Measurement from {detection.child_frame_id}: {result}",
                    throttle_duration_sec=1.0,
                )

    def publish(self):
        if self.filter.stamp is None:
            return
        now = self.get_clock().now()
        # Never predict backwards, e.g. right after a restart from a measurement stamped after `now`.
        position, velocity, orientation, angular_velocity = self.filter.predicted(
            max(0.0, now.nanoseconds * 1e-9 - self.filter.stamp)
        )
        body_velocity = quat_to_matrix(orientation).T @ velocity
        out = Odometry()
        out.header.stamp = now.to_msg()
        out.header.frame_id = self.world_frame
        out.child_frame_id = self.target_frame
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = (
            position.tolist()
        )
        (
            out.pose.pose.orientation.x,
            out.pose.pose.orientation.y,
            out.pose.pose.orientation.z,
            out.pose.pose.orientation.w,
        ) = orientation.tolist()
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = (
            body_velocity.tolist()
        )
        (
            out.twist.twist.angular.x,
            out.twist.twist.angular.y,
            out.twist.twist.angular.z,
        ) = angular_velocity.tolist()
        self.publisher.publish(out)


def main():
    rclpy.init()
    node = SatelliteMotionEstimator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
