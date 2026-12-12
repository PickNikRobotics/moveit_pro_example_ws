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

"""Convert body-frame velocity to the Duo simulation's world-axis planar actuators.

The private planar encoder heading supplies the actuator coordinate conversion, not navigation localization.
Four sources reach the base, each on a topic from config/base_command_arbitration.yaml:

- teleop: TwistStamped from a joystick, in base_link (an empty frame_id means base_link). Active for
  teleop.hold_sec after any message, even a zero or rejected one.
- undock: the Objective's velocity-only VelocityForceCommand. Active from /market_sim/acquire_undock to
  /market_sim/release_undock.
- cmd_vel: TwistStamped in base_link from any other client. Active for twist_timeout_sec after any message.
- nav2: Twist from the Nav2 controller and recoveries. Active for twist_timeout_sec after any message.

The highest-priority active source in source_priority (default teleop, undock, cmd_vel, nav2) owns the base,
and messages from lower sources are discarded while it is active. With no source active, the last source in
the list owns the base. Every change of owner publishes one zero command, and the new owner drives only with a
command received after the change. The owner is latched on /market_sim/base_command_owner. All inputs share
localization, reset-controller heartbeat, timestamp and encoder watchdogs. No ground-truth pose topic is consumed.
"""

import math

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from moveit_pro_controllers_msgs.msg import VelocityForceCommand
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import Trigger

TELEOP, UNDOCK, CMD_VEL, NAV2 = "teleop", "undock", "cmd_vel", "nav2"
SOURCES = (TELEOP, UNDOCK, CMD_VEL, NAV2)
DEFAULT_TOPICS = {
    TELEOP: "/market_sim/teleop_cmd_vel",
    UNDOCK: "/market_sim/undock_velocity_command",
    CMD_VEL: "/cmd_vel",
    NAV2: "/nav2_cmd_vel",
}
ZERO = [0.0, 0.0, 0.0]


def planar_velocities(vx, vy, wz, yaw):
    """World-axis actuator velocities for a finite body-frame twist and heading."""
    if not all(math.isfinite(value) for value in (vx, vy, wz, yaw)):
        raise ValueError(
            "Cannot convert a non-finite base velocity or encoder heading."
        )
    c, s = math.cos(yaw), math.sin(yaw)
    return [vx * c - vy * s, vx * s + vy * c, wz]


def safe_command(
    twist, yaw, command_age, feedback_age, timeout, max_linear, max_angular
):
    """Stop on missing/stale data; bound planar speed before rotating into actuator axes."""
    if (
        twist is None
        or yaw is None
        or not 0 <= command_age <= timeout
        or not 0 <= feedback_age <= timeout
    ):
        return list(ZERO)
    vx, vy, wz = twist.linear.x, twist.linear.y, twist.angular.z
    if not all(math.isfinite(v) for v in (vx, vy, wz, yaw)) or any(
        value != 0.0 for value in (twist.linear.z, twist.angular.x, twist.angular.y)
    ):
        return list(ZERO)
    scale = max(1.0, math.hypot(vx, vy) / max_linear)
    return planar_velocities(
        vx / scale, vy / scale, max(-max_angular, min(max_angular, wz)), yaw
    )


def validate_priority(priority):
    """The source priority, highest first, as a tuple; it must name every source exactly once."""
    priority = tuple(priority)
    if len(priority) != len(SOURCES) or set(priority) != set(SOURCES):
        raise ValueError(
            f"source_priority must list {', '.join(SOURCES)} exactly once each, highest priority first; got "
            f"{list(priority)}. Check config/base_command_arbitration.yaml."
        )
    return priority


def command_owner(priority, active):
    """The highest-priority active source; the lowest-priority source when none is active."""
    return next((source for source in priority if active[source]), priority[-1])


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


class BaseTwistToPlanar(Node):
    """Fail closed when a velocity command cannot be placed in the actuator frame."""

    def __init__(self, **kwargs):
        super().__init__("base_twist_to_planar", **kwargs)
        self._timeout = float(self.declare_parameter("twist_timeout_sec", 0.5).value)
        # How long teleop keeps the base after its last message, before the next source resumes.
        self._teleop_hold = float(self.declare_parameter("teleop.hold_sec", 1.0).value)
        self._priority = validate_priority(
            self.declare_parameter("source_priority", list(SOURCES)).value
        )
        self._topics = {
            source: str(self.declare_parameter(f"{source}.topic", topic).value)
            for source, topic in DEFAULT_TOPICS.items()
        }
        # Launch supplies the limits from the robot's base_jvc controller configuration.
        self._max_linear = float(
            self.declare_parameter("max_linear_velocity", 0.0).value
        )
        self._max_angular = float(
            self.declare_parameter("max_angular_velocity", 0.0).value
        )
        if not all(
            math.isfinite(v) and v > 0
            for v in (
                self._timeout,
                self._teleop_hold,
                self._max_linear,
                self._max_angular,
            )
        ):
            raise ValueError(
                "Base command limits, twist_timeout_sec and teleop.hold_sec must be finite and positive; check config/base_command_arbitration.yaml and the market_sim driver launch parameters."
            )
        # Per source: the latest usable twist, its timestamp for the watchdog, and when it arrived.
        self._commands = {source: (None, 0, 0) for source in SOURCES}
        # When each source's last message arrived, for the time-limited activity of teleop, cmd_vel and nav2.
        self._received_at = {TELEOP: None, CMD_VEL: None, NAV2: None}
        self._owner = self._priority[-1]
        self._handover_at = 0
        self._yaw = None
        self._feedback_at = self._ready_at = 0
        self._localization_ready = False
        self._reset_hold = True
        self._reset_hold_at = 0
        self._undock_active = False
        self._pub = self.create_publisher(Float64MultiArray, "/base_jgvc/commands", 10)
        self._owner_pub = self.create_publisher(
            String,
            "/market_sim/base_command_owner",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._owner_pub.publish(String(data=self._owner))
        self.create_subscription(
            Bool,
            "/market_sim/reset_controller_hold",
            self._on_reset_hold,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(Trigger, "/market_sim/acquire_undock", self._acquire_undock)
        self.create_service(Trigger, "/market_sim/release_undock", self._release_undock)
        self.create_subscription(
            Bool, "/market_sim/localization_ready", self._on_ready, 10
        )
        self.create_subscription(
            TwistStamped, self._topics[TELEOP], self._on_teleop, 10
        )
        self.create_subscription(Twist, self._topics[NAV2], self._on_twist, 10)
        self.create_subscription(
            TwistStamped, self._topics[CMD_VEL], self._on_stamped_twist, 10
        )
        self.create_subscription(
            VelocityForceCommand,
            self._topics[UNDOCK],
            self._on_undock_command,
            10,
        )
        self.create_subscription(
            JointState,
            "/base_state_broadcaster/joint_states",
            self._on_encoder,
            qos_profile_sensor_data,
        )
        self.create_timer(0.02, self._tick)

    def _now(self):
        return self.get_clock().now().nanoseconds

    def _store(self, source, twist, stamp):
        self._commands[source] = (twist, stamp, self._now())

    def _active(self, now):
        def recent(source, window):
            at = self._received_at[source]
            return at is not None and 0 <= (now - at) / 1e9 <= window

        return {
            TELEOP: recent(TELEOP, self._teleop_hold),
            UNDOCK: self._undock_active,
            CMD_VEL: recent(CMD_VEL, self._timeout),
            NAV2: recent(NAV2, self._timeout),
        }

    def _outranked(self, source):
        """Whether a higher-priority source is active, so a message from source is discarded."""
        active = self._active(self._now())
        return any(
            active[higher] for higher in self._priority[: self._priority.index(source)]
        )

    def _clear_commands(self):
        for source in self._commands:
            self._commands[source] = (None, 0, 0)

    def _on_ready(self, msg):
        self._localization_ready = msg.data
        self._ready_at = self._now()
        if not msg.data:
            self._clear_commands()

    def _on_reset_hold(self, msg):
        self._reset_hold = msg.data
        self._reset_hold_at = self._now()
        if msg.data:
            self._clear_commands()

    def _acquire_undock(self, _request, response):
        if self._undock_active:
            response.message = "Undock already owns the base command; wait for Undock From D4 to finish."
            return response
        self._undock_active = True
        self._commands[UNDOCK] = (None, 0, 0)
        self._tick()
        response.success = True
        response.message = "Undock is active; it owns the base command unless a higher-priority source is active."
        return response

    def _release_undock(self, _request, response):
        self._undock_active = False
        self._commands[UNDOCK] = (None, 0, 0)
        self._tick()
        response.success = True
        response.message = (
            "Undock released the base command; only new commands can resume motion."
        )
        return response

    def _on_teleop(self, msg):
        # Any teleop message takes the base, so a malformed one still stops it rather than yielding to automation.
        self._received_at[TELEOP] = self._now()
        if self._outranked(TELEOP):
            return
        if msg.header.frame_id not in ("", "base_link"):
            self._commands[TELEOP] = (None, 0, 0)
            self.get_logger().error(
                f"Rejected {self._topics[TELEOP]} frame '{msg.header.frame_id}'; publish the Duo teleop twist in base_link.",
                throttle_duration_sec=1.0,
            )
            return
        self._store(TELEOP, msg.twist, stamp_ns(msg.header.stamp))

    def _on_twist(self, msg):
        self._received_at[NAV2] = self._now()
        if self._outranked(NAV2):
            return
        self._store(NAV2, msg, self._now())

    def _on_stamped_twist(self, msg):
        self._received_at[CMD_VEL] = self._now()
        if self._outranked(CMD_VEL):
            return
        if msg.header.frame_id != "base_link":
            self._commands[CMD_VEL] = (None, 0, 0)
            self.get_logger().error(
                f"Rejected {self._topics[CMD_VEL]} frame '{msg.header.frame_id}'; publish the Duo twist in base_link."
            )
            return
        self._store(CMD_VEL, msg.twist, stamp_ns(msg.header.stamp))

    def _on_undock_command(self, msg):
        if not self._undock_active or self._outranked(UNDOCK):
            return
        axes = ("x", "y", "z", "rx", "ry", "rz")
        selected = tuple(getattr(msg.velocity_controlled_axes, axis) for axis in axes)
        rotation = msg.control_frame_offset.rotation
        wrench = (
            msg.wrench.force.x,
            msg.wrench.force.y,
            msg.wrench.force.z,
            msg.wrench.torque.x,
            msg.wrench.torque.y,
            msg.wrench.torque.z,
        )
        if (
            msg.control_frame_id != "base_link"
            or selected != (True, True, False, False, False, True)
            or any(getattr(msg.force_controlled_axes, axis) for axis in axes)
            or any(value != 0.0 for value in wrench)
            or msg.wrench_gain != 0.0
            or msg.nullspace_component
            or any(value != 0.0 for value in (rotation.x, rotation.y, rotation.z))
            or rotation.w not in (0.0, 1.0)
            or any(
                value != 0.0
                for value in (
                    msg.control_frame_offset.translation.x,
                    msg.control_frame_offset.translation.y,
                    msg.control_frame_offset.translation.z,
                )
            )
        ):
            self._commands[UNDOCK] = (None, 0, 0)
            self.get_logger().error(
                f"Rejected {self._topics[UNDOCK]}: requires base_link, unrotated planar velocity axes and no force/nullspace control; check Undock From D4 ports."
            )
            return
        self._store(UNDOCK, msg.twist, stamp_ns(msg.header.stamp))

    def _on_encoder(self, msg):
        try:
            self._yaw = msg.position[msg.name.index("planar_theta")]
        except (ValueError, IndexError):
            self._yaw = None
            self.get_logger().error(
                "Missing planar_theta position on /base_state_broadcaster/joint_states; check its joints and interfaces."
            )
            return
        self._feedback_at = stamp_ns(msg.header.stamp)

    def _tick(self):
        now = self._now()
        owner = command_owner(self._priority, self._active(now))
        if owner != self._owner:
            self.get_logger().info(
                f"Base command owner: {self._owner} -> {owner}; publishing zero."
            )
            self._owner, self._handover_at = owner, now
            self._owner_pub.publish(String(data=owner))
            self._pub.publish(Float64MultiArray(data=list(ZERO)))
            return
        twist, stamp, received_at = self._commands[owner]
        ready = (
            self._localization_ready
            and not self._reset_hold
            and 0 <= (now - self._reset_hold_at) / 1e9 <= self._timeout
            and 0 <= (now - self._ready_at) / 1e9 <= self._timeout
            # A command from before the handover belongs to the previous ownership.
            and received_at > self._handover_at
        )
        command = safe_command(
            twist if ready else None,
            self._yaw,
            (now - stamp) / 1e9,
            (now - self._feedback_at) / 1e9,
            self._timeout,
            self._max_linear,
            self._max_angular,
        )
        self._pub.publish(Float64MultiArray(data=command))


def main():
    rclpy.init()
    node = BaseTwistToPlanar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    if rclpy.ok():
        node._pub.publish(Float64MultiArray(data=list(ZERO)))
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
