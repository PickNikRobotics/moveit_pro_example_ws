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

#include <factory_sim/register_point_clouds_from_yaw_seeds.hpp>

#include <pcl/common/centroid.h>
#include <pcl/filters/filter.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <algorithm>
#include <cmath>
#include <functional>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <limits>
#include <moveit_pro_behavior_interface/get_required_ports.hpp>
#include <optional>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <vector>

namespace factory_sim
{
namespace
{
constexpr auto kPortIDBasePointCloud = "base_point_cloud";
constexpr auto kPortIDTargetPointCloud = "target_point_cloud";
constexpr auto kPortIDYawSeedCount = "yaw_seed_count";
constexpr auto kPortIDMaxIterations = "max_iterations";
constexpr auto kPortIDMaxCorrespondenceDistance = "max_correspondence_distance";
constexpr auto kPortIDTargetPoseInBaseFrame = "target_pose_in_base_frame";
constexpr auto kPortIDFitnessScore = "fitness_score";
constexpr auto kPortIDRunnerUpScore = "runner_up_score";
// Results closer than this in yaw are the same alignment, not a competing one.
constexpr double kDistinctYawRad = 30.0 * M_PI / 180.0;

pcl::PointCloud<pcl::PointXYZ>::Ptr finitePoints(const pcl::PointCloud<pcl::PointXYZ>& raw)
{
  auto finite = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::Indices kept;
  pcl::removeNaNFromPointCloud(raw, *finite, kept);
  return finite;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr cloudFromMessage(const sensor_msgs::msg::PointCloud2& msg)
{
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::fromROSMsg(msg, *cloud);
  return cloud;
}

// Mean squared distance from each point of `from` to its nearest point of `to`.
double meanSquaredNearest(const pcl::PointCloud<pcl::PointXYZ>& from, const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& to)
{
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(to);
  pcl::Indices index(1);
  std::vector<float> squared(1);
  double sum = 0.0;
  for (const auto& point : from)
  {
    tree.nearestKSearch(point, 1, index, squared);
    sum += squared[0];
  }
  return sum / static_cast<double>(from.size());
}

double yawOf(const Eigen::Isometry3d& transform)
{
  const Eigen::Vector3d x = transform.linear() * Eigen::Vector3d::UnitX();
  return std::atan2(x.y(), x.x());
}

double yawDistance(double a, double b)
{
  return std::abs(std::remainder(a - b, 2.0 * M_PI));
}
}  // namespace

tl::expected<YawSeededRegistration, std::string>
registerFromYawSeeds(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& base_in,
                     const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& target_in, int yaw_seed_count, int max_iterations,
                     double max_correspondence_distance, const std::function<bool()>& should_stop)
{
  if (yaw_seed_count < 1)
    return tl::make_unexpected("yaw_seed_count must be at least 1, got " + std::to_string(yaw_seed_count) + ".");
  if (max_iterations < 1)
    return tl::make_unexpected("max_iterations must be at least 1, got " + std::to_string(max_iterations) + ".");
  if (!(max_correspondence_distance > 0.0))
    return tl::make_unexpected("max_correspondence_distance must be positive, got " +
                               std::to_string(max_correspondence_distance) + ".");
  if (!base_in || !target_in)
    return tl::make_unexpected("Base and target point clouds must not be null.");
  const auto base = finitePoints(*base_in);
  const auto target = finitePoints(*target_in);
  if (base->empty())
    return tl::make_unexpected("Base point cloud has no valid points.");
  if (target->empty())
    return tl::make_unexpected("Target point cloud has no valid points.");

  Eigen::Vector4d base_centroid;
  Eigen::Vector4d target_centroid;
  pcl::compute3DCentroid(*base, base_centroid);
  pcl::compute3DCentroid(*target, target_centroid);

  struct Candidate
  {
    Eigen::Isometry3d transform;
    double score;
    double yaw;
  };
  std::vector<Candidate> candidates;
  for (int seed = 0; seed < yaw_seed_count; ++seed)
  {
    if (should_stop())
      return tl::make_unexpected("Registration was halted.");
    const double seed_yaw = 2.0 * M_PI * seed / yaw_seed_count;
    const Eigen::Isometry3d guess = Eigen::Translation3d(target_centroid.head<3>()) *
                                    Eigen::AngleAxisd(seed_yaw, Eigen::Vector3d::UnitZ()) *
                                    Eigen::Translation3d(-base_centroid.head<3>());

    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    icp.setMaximumIterations(max_iterations);
    icp.setMaxCorrespondenceDistance(max_correspondence_distance);
    icp.setInputSource(base);
    icp.setInputTarget(target);
    auto aligned = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    icp.align(*aligned, guess.matrix().cast<float>());
    if (!icp.hasConverged())
      continue;
    const Eigen::Isometry3d transform(icp.getFinalTransformation().cast<double>());
    const double score = 0.5 * (meanSquaredNearest(*aligned, target) + meanSquaredNearest(*target, aligned));
    candidates.push_back({ transform, score, yawOf(transform) });
  }
  std::optional<YawSeededRegistration> best;
  if (!candidates.empty())
  {
    const auto winner = std::min_element(candidates.begin(), candidates.end(),
                                         [](const Candidate& a, const Candidate& b) { return a.score < b.score; });
    double runner_up = std::numeric_limits<double>::infinity();
    for (const auto& candidate : candidates)
    {
      if (yawDistance(candidate.yaw, winner->yaw) > kDistinctYawRad)
        runner_up = std::min(runner_up, candidate.score);
    }
    best = YawSeededRegistration{ winner->transform, winner->score, runner_up, winner->yaw };
  }
  if (!best)
    return tl::make_unexpected("ICP did not converge from any of the " + std::to_string(yaw_seed_count) +
                               " yaw seeds; try a larger max_correspondence_distance.");
  return *best;
}

tl::expected<void, std::string> RegisterPointCloudsFromYawSeeds::doHalt()
{
  halt_requested_ = true;
  return {};
}

RegisterPointCloudsFromYawSeeds::RegisterPointCloudsFromYawSeeds(
    const std::string& name, const BT::NodeConfiguration& config,
    const std::shared_ptr<moveit_pro::behaviors::BehaviorContext>& shared_resources)
  : AsyncBehaviorBase(name, config, shared_resources)
{
}

BT::PortsList RegisterPointCloudsFromYawSeeds::providedPorts()
{
  return {
    BT::InputPort<sensor_msgs::msg::PointCloud2>(kPortIDBasePointCloud, "{point_cloud}",
                                                 "The cloud to move, such as a part model placed at a guess pose."),
    BT::InputPort<sensor_msgs::msg::PointCloud2>(kPortIDTargetPointCloud, "{target_point_cloud}",
                                                 "The measured cloud, in the same frame as the base cloud, whose z "
                                                 "axis must be vertical."),
    BT::InputPort<int>(kPortIDYawSeedCount, 8,
                       "Number of evenly spaced yaw seeds about the vertical axis. Each runs one ICP."),
    BT::InputPort<int>(kPortIDMaxIterations, 50, "ICP iteration limit per seed."),
    BT::InputPort<double>(kPortIDMaxCorrespondenceDistance, 0.05, "ICP correspondence distance in meters."),
    BT::OutputPort<geometry_msgs::msg::PoseStamped>(kPortIDTargetPoseInBaseFrame, "{target_pose}",
                                                    "Transform that moves the base cloud onto the target cloud, in "
                                                    "the base cloud's frame, as RegisterPointClouds outputs it."),
    BT::OutputPort<double>(kPortIDFitnessScore, "{fitness_score}",
                           "Two-sided fit of the winning result in square meters: the mean of the squared distances "
                           "from aligned base points to the target and from target points to the aligned base."),
    BT::OutputPort<double>(kPortIDRunnerUpScore, "{runner_up_score}",
                           "Best two-sided fit among results more than 30 degrees of yaw from the winner, in square "
                           "meters, or infinity when every seed converged to the winner. Close to fitness_score means "
                           "the yaw is ambiguous."),
  };
}

BT::KeyValueVector RegisterPointCloudsFromYawSeeds::metadata()
{
  return { { "subcategory", "Perception - 3D Point Cloud" },
           { "description", "<p>Registers a part model point cloud to a measured point cloud by running ICP from "
                            "several yaw seeds about the vertical and keeping the best fit, for a part lying at an "
                            "unknown rotation.</p>" } };
}

tl::expected<bool, std::string> RegisterPointCloudsFromYawSeeds::doWork()
{
  const auto ports =
      moveit_pro::behaviors::getRequiredInputs(getInput<sensor_msgs::msg::PointCloud2>(kPortIDBasePointCloud),
                                               getInput<sensor_msgs::msg::PointCloud2>(kPortIDTargetPointCloud),
                                               getInput<int>(kPortIDYawSeedCount), getInput<int>(kPortIDMaxIterations),
                                               getInput<double>(kPortIDMaxCorrespondenceDistance));
  if (!ports)
    return tl::make_unexpected("Failed to get required value from input data port: " + ports.error());
  const auto& [base_msg, target_msg, yaw_seed_count, max_iterations, max_correspondence_distance] = ports.value();
  if (base_msg.header.frame_id != target_msg.header.frame_id)
    return tl::make_unexpected("Base and target point clouds must share a frame, got '" + base_msg.header.frame_id +
                               "' and '" + target_msg.header.frame_id + "'.");

  halt_requested_ = false;
  // Allow doHalt() to run while the seeds are registering, so a halt stops before the next seed. This comes after the
  // reset so that the reset cannot erase a halt that doHalt() has already recorded.
  notifyCanHalt();
  const auto result =
      registerFromYawSeeds(cloudFromMessage(base_msg), cloudFromMessage(target_msg), yaw_seed_count, max_iterations,
                           max_correspondence_distance, [this] { return halt_requested_.load(); });
  if (!result)
    return tl::make_unexpected(result.error());

  geometry_msgs::msg::PoseStamped out;
  out.header = base_msg.header;
  out.pose = tf2::toMsg(result->base_to_target);
  setOutput(kPortIDTargetPoseInBaseFrame, out);
  setOutput(kPortIDFitnessScore, result->fitness_score);
  setOutput(kPortIDRunnerUpScore, result->runner_up_score);
  getBehaviorContext()->logger->publishInfoMessage(
      name(), "Registered at yaw " + std::to_string(result->yaw * 180.0 / M_PI) + " deg, fit " +
                  std::to_string(result->fitness_score * 1e6) + " mm^2, runner-up fit " +
                  std::to_string(result->runner_up_score * 1e6) + " mm^2.");
  return true;
}
}  // namespace factory_sim
