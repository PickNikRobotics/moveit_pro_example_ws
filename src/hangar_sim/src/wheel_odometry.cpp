// Copyright 2026 PickNik Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the PickNik Inc. nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <clearpath_mecanum_drive_controller/odometry.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>

// Read-only prototype: uses measured wheel states in every controller mode, including idle.
class WheelOdometry final : public rclcpp::Node
{
public:
  WheelOdometry() : Node("wheel_odometry")
  {
    wheel_names_ = declare_parameter<std::vector<std::string>>("wheel_names");
    const double radius = declare_parameter<double>("wheel_radius");
    const double geometry = declare_parameter<double>("wheel_geometry");
    if (wheel_names_.size() != 4 || !std::isfinite(radius) || radius <= 0.0 || !std::isfinite(geometry) ||
        geometry <= 0.0)
    {
      throw std::invalid_argument("Wheel odometry needs four wheel names and positive finite geometry parameters.");
    }
    radius_ = radius;
    geometry_ = geometry;
    const double publish_rate = declare_parameter<double>("publish_rate", 50.0);
    if (!std::isfinite(publish_rate) || publish_rate <= 0.0)
    {
      throw std::invalid_argument("Wheel odometry publish_rate must be positive and finite.");
    }
    publish_period_ = 1.0 / publish_rate;
    publisher_ = create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10).reliable());
    truth_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        "/ground_truth/odom", rclcpp::QoS(10).reliable(), [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
          truth_ = message;
          if (!initialized_)
          {
            reset();
          }
        });
    subscription_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::JointState::ConstSharedPtr message) { update(*message); });
    reset_service_ =
        create_service<std_srvs::srv::Trigger>("~/reset", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                                                                 std_srvs::srv::Trigger::Response::SharedPtr response) {
          if (!truth_ || (now() - rclcpp::Time(truth_->header.stamp)).seconds() > 0.5)
          {
            response->success = false;
            response->message = "Fresh simulation ground truth is unavailable. Reset the simulator and retry.";
            return;
          }
          reset();
          response->success = true;
        });
  }

private:
  void reset()
  {
    odometry_ = clearpath_mecanum_drive_controller::Odometry();
    odometry_.setWheelsParams(geometry_, radius_);
    odometry_.init(now(), { 0.0, 0.0, 0.0 });
    origin_ = truth_->pose.pose;
    tf2::Quaternion quaternion(origin_.orientation.x, origin_.orientation.y, origin_.orientation.z,
                               origin_.orientation.w);
    double roll = 0.0;
    double pitch = 0.0;
    tf2::Matrix3x3(quaternion).getRPY(roll, pitch, origin_yaw_);
    last_stamp_.reset();
    last_publish_stamp_.reset();
    initialized_ = true;
  }

  void update(const sensor_msgs::msg::JointState& message)
  {
    if (!initialized_)
    {
      return;
    }
    std::array<double, 4> velocities{};
    for (std::size_t wheel = 0; wheel < wheel_names_.size(); ++wheel)
    {
      const auto found = std::find(message.name.begin(), message.name.end(), wheel_names_[wheel]);
      const std::size_t index = static_cast<std::size_t>(std::distance(message.name.begin(), found));
      if (found == message.name.end() || index >= message.velocity.size() || !std::isfinite(message.velocity[index]))
      {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Missing or invalid wheel velocity. Check /joint_states; odometry publication is withheld.");
        last_stamp_.reset();
        return;
      }
      velocities[wheel] = message.velocity[index];
    }
    const rclcpp::Time stamp(message.header.stamp);
    if (!last_stamp_)
    {
      last_stamp_ = stamp;
      return;
    }
    const double dt = (stamp - *last_stamp_).seconds();
    if (dt <= 0.0)
    {
      return;
    }
    last_stamp_ = stamp;
    if (dt > 0.1 || !odometry_.update(velocities[0], velocities[1], velocities[2], velocities[3], dt))
    {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Wheel-state interval is invalid or exceeds 0.1 s. Check /joint_states timing; odometry is withheld.");
      return;
    }
    // Integrate every sample, but bound message delivery and downstream callback load.
    if (last_publish_stamp_ && (stamp - *last_publish_stamp_).seconds() < publish_period_)
    {
      return;
    }
    last_publish_stamp_ = stamp;
    nav_msgs::msg::Odometry output;
    output.header.stamp = stamp;
    output.header.frame_id = "odom";
    output.child_frame_id = "ridgeback_base_link";
    output.pose.pose.position.x =
        origin_.position.x + std::cos(origin_yaw_) * odometry_.getX() - std::sin(origin_yaw_) * odometry_.getY();
    output.pose.pose.position.y =
        origin_.position.y + std::sin(origin_yaw_) * odometry_.getX() + std::cos(origin_yaw_) * odometry_.getY();
    output.pose.pose.position.z = origin_.position.z;
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, origin_yaw_ + odometry_.getRz());
    output.pose.pose.orientation.x = orientation.x();
    output.pose.pose.orientation.y = orientation.y();
    output.pose.pose.orientation.z = orientation.z();
    output.pose.pose.orientation.w = orientation.w();
    output.twist.twist.linear.x = odometry_.getVx();
    output.twist.twist.linear.y = odometry_.getVy();
    output.twist.twist.angular.z = odometry_.getWz();
    output.pose.covariance[0] = output.pose.covariance[7] = 0.001;
    output.pose.covariance[35] = 0.03;
    output.pose.covariance[14] = output.pose.covariance[21] = output.pose.covariance[28] = 1e6;
    output.twist.covariance = output.pose.covariance;
    publisher_->publish(output);
  }

  clearpath_mecanum_drive_controller::Odometry odometry_;
  std::vector<std::string> wheel_names_;
  double radius_ = 0.0;
  double geometry_ = 0.0;
  double origin_yaw_ = 0.0;
  bool initialized_ = false;
  geometry_msgs::msg::Pose origin_;
  std::optional<rclcpp::Time> last_stamp_;
  std::optional<rclcpp::Time> last_publish_stamp_;
  double publish_period_ = 0.0;
  nav_msgs::msg::Odometry::ConstSharedPtr truth_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truth_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WheelOdometry>());
  rclcpp::shutdown();
  return 0;
}
