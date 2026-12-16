#! /usr/bin/env python3

# Copyright 2024 PickNik Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from moveit_studio_utils_py.launch_common import NodeWithAnsiLogging


TAG_OFFSETS = (("0", "-0.2"), ("0.2", "0.2"), ("-0.2", "0.2"))
TAG_SUFFIXES = ("", "_wrist")
TAG_FRAME_PREFIX = "satellite_tag_"
TARGET_FRAME_PREFIX = "target_frame_"
# Optical frames of the cameras whose detectors publish the tags, in the order of the estimator's variances.
CAMERA_FRAMES = ["servicer_camera_optical_frame", "wrist_camera_optical_frame"]


def generate_launch_description():
    return LaunchDescription(
        [
            # Set the rigid transforms between the AR tags and the target frame to be tracked. Each
            # camera's detector names its tags differently, so each gets its own copy of the offsets.
            *(
                NodeWithAnsiLogging(
                    package="tf2_ros",
                    executable="static_transform_publisher",
                    output="log",
                    arguments=[
                        "--x",
                        x,
                        "--y",
                        y,
                        "--z",
                        "0",
                        "--roll",
                        "0",
                        "--pitch",
                        "0",
                        "--yaw",
                        "0",
                        "--frame-id",
                        f"{TAG_FRAME_PREFIX}{tag}{suffix}",
                        "--child-frame-id",
                        f"{TARGET_FRAME_PREFIX}{TAG_FRAME_PREFIX}{tag}{suffix}",
                    ],
                )
                for suffix in TAG_SUFFIXES
                for tag, (x, y) in enumerate(TAG_OFFSETS)
            ),
            # Estimates the target frame's pose and twist from the tag detections and publishes them
            # on /odom_filtered for the grapple Objective.
            NodeWithAnsiLogging(
                package="space_satellite_sim",
                executable="satellite_motion_estimator.py",
                name="satellite_motion_estimator",
                parameters=[
                    {
                        "tag_frame_prefix": TAG_FRAME_PREFIX,
                        "target_frame_prefix": TARGET_FRAME_PREFIX,
                        "camera_frames": CAMERA_FRAMES,
                    }
                ],
            ),
        ]
    )
