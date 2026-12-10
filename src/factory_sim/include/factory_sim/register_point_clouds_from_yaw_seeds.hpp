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

#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <Eigen/Geometry>
#include <atomic>
#include <functional>
#include <future>
#include <moveit_pro_behavior_interface/async_behavior_base.hpp>
#include <string>
#include <tl/expected.hpp>

namespace factory_sim
{
/** @brief The best alignment found over the yaw seeds. */
struct YawSeededRegistration
{
  /** Transform that moves the base cloud onto the target cloud, in the clouds' shared frame. */
  Eigen::Isometry3d base_to_target;
  /**
   * Two-sided fit in square meters: the mean of the squared distance from each aligned base point to its nearest
   * target point and from each target point to its nearest aligned base point. A fit that covers the target with the
   * wrong part of the base scores worse than one-sided ICP fitness shows.
   */
  double fitness_score;
  /** Best two-sided score among seeds whose result is more than 30 degrees of yaw from the winner, or infinity. */
  double runner_up_score;
  /** Yaw of the winning result about the vertical, in radians. */
  double yaw;
};

/**
 * @brief Align a base cloud to a target cloud by running ICP from several yaw seeds and keeping the best fit.
 * @details Seed k rotates the base cloud by k * 360 / yaw_seed_count degrees about the vertical axis through its
 * centroid and moves that centroid onto the target's, then ICP refines it. The result with the lowest two-sided
 * score wins. Both clouds must share a frame whose z axis is vertical.
 * @param base The cloud to move, such as a part model placed at a guess pose.
 * @param target The measured cloud, such as one segmented part.
 * @param yaw_seed_count Number of yaw seeds, at least 1.
 * @param max_iterations ICP iteration limit per seed.
 * @param max_correspondence_distance ICP correspondence distance in meters.
 * @param should_stop Checked between seeds; when it returns true, registration stops with an error.
 * @return The best alignment, or why none was found.
 */
[[nodiscard]] tl::expected<YawSeededRegistration, std::string> registerFromYawSeeds(
    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& base, const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& target,
    int yaw_seed_count, int max_iterations, double max_correspondence_distance,
    const std::function<bool()>& should_stop = [] { return false; });

/**
 * @brief Registers a base point cloud to a target point cloud from several yaw seeds, for a part whose rotation about
 * the vertical is unknown.
 * @details Outputs the same transform as RegisterPointClouds, so it drops into the same pose composition, plus the
 * fitness score of the winning seed.
 *
 * | Data Port Name              | Port Type | Object Type                         |
 * | --------------------------- | --------- | ----------------------------------- |
 * | base_point_cloud            | input     | sensor_msgs::msg::PointCloud2       |
 * | target_point_cloud          | input     | sensor_msgs::msg::PointCloud2       |
 * | yaw_seed_count              | input     | int                                 |
 * | max_iterations              | input     | int                                 |
 * | max_correspondence_distance | input     | double                              |
 * | target_pose_in_base_frame   | output    | geometry_msgs::msg::PoseStamped     |
 * | fitness_score               | output    | double                              |
 * | runner_up_score             | output    | double                              |
 */
class RegisterPointCloudsFromYawSeeds final : public moveit_pro::behaviors::AsyncBehaviorBase
{
public:
  /**
   * @param name Name of the Behavior instance.
   * @param config Port configuration.
   * @param shared_resources Shared Behavior context.
   */
  RegisterPointCloudsFromYawSeeds(const std::string& name, const BT::NodeConfiguration& config,
                                  const std::shared_ptr<moveit_pro::behaviors::BehaviorContext>& shared_resources);

  static BT::PortsList providedPorts();
  static BT::KeyValueVector metadata();

private:
  tl::expected<bool, std::string> doWork() override;
  tl::expected<void, std::string> doHalt() override;
  std::shared_future<tl::expected<bool, std::string>>& getFuture() override
  {
    return future_;
  }
  std::shared_future<tl::expected<bool, std::string>> future_;
  std::atomic<bool> halt_requested_{ false };
};
}  // namespace factory_sim
