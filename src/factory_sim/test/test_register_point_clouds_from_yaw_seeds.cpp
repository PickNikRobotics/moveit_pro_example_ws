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

#include <gtest/gtest.h>

#include <pcl/common/transforms.h>
#include <cmath>
#include <factory_sim/register_point_clouds_from_yaw_seeds.hpp>

namespace
{
// A flat L of points in the z = 0 plane: no rotational symmetry, so only one yaw aligns it with itself.
pcl::PointCloud<pcl::PointXYZ>::Ptr lShape()
{
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int i = 0; i < 60; ++i)
    for (int j = 0; j < 10; ++j)
      cloud->push_back({ 0.002f * i, 0.002f * j, 0.0f });
  for (int i = 0; i < 10; ++i)
    for (int j = 10; j < 30; ++j)
      cloud->push_back({ 0.002f * i, 0.002f * j, 0.0f });
  return cloud;
}

// A flat rectangle: turning it 180 degrees about its center fits as well as the original.
pcl::PointCloud<pcl::PointXYZ>::Ptr rectangle()
{
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int i = 0; i < 60; ++i)
    for (int j = 0; j < 20; ++j)
      cloud->push_back({ 0.002f * i, 0.002f * j, 0.0f });
  return cloud;
}

Eigen::Isometry3d placement(double yaw)
{
  return Eigen::Translation3d(0.3, -0.2, 0.25) * Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ());
}

double yawOf(const Eigen::Isometry3d& transform)
{
  const Eigen::Vector3d x = transform.linear() * Eigen::Vector3d::UnitX();
  return std::atan2(x.y(), x.x());
}

double angleBetween(double a, double b)
{
  return std::abs(std::remainder(a - b, 2.0 * M_PI));
}
}  // namespace

TEST(RegisterFromYawSeeds, RecoversALargeRotationThatOneSeedMisses)
{
  const auto base = lShape();
  const double true_yaw = 3.0 * M_PI / 4.0;
  auto target = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::transformPointCloud(*base, *target, placement(true_yaw).matrix().cast<float>());

  const auto seeded = factory_sim::registerFromYawSeeds(base, target, 8, 50, 0.05);
  ASSERT_TRUE(seeded) << seeded.error();
  EXPECT_LT(angleBetween(yawOf(seeded->base_to_target), true_yaw), 0.02);
  EXPECT_LT((seeded->base_to_target.translation() - placement(true_yaw).translation()).norm(), 0.002);
  EXPECT_LT(seeded->fitness_score, 1e-6);
  EXPECT_LT(angleBetween(seeded->yaw, true_yaw), 0.02);
  // An L has no second yaw that fits, so the best distinct alternative scores far worse.
  EXPECT_GT(seeded->runner_up_score, 100.0 * seeded->fitness_score);

  const auto single = factory_sim::registerFromYawSeeds(base, target, 1, 50, 0.05);
  ASSERT_TRUE(single) << single.error();
  EXPECT_GT(angleBetween(yawOf(single->base_to_target), true_yaw), 0.2);
  EXPECT_GT(single->fitness_score, seeded->fitness_score);
}

TEST(RegisterFromYawSeeds, ReportsAnAmbiguousYawThroughTheRunnerUp)
{
  const auto base = rectangle();
  auto target = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::transformPointCloud(*base, *target, placement(0.4).matrix().cast<float>());

  const auto result = factory_sim::registerFromYawSeeds(base, target, 8, 50, 0.05);
  ASSERT_TRUE(result) << result.error();
  EXPECT_LT(result->fitness_score, 1e-6);
  // The 180-degree turn of a rectangle fits too, so the best distinct alternative is nearly as good.
  EXPECT_LT(result->runner_up_score, 1e-6);
}

TEST(RegisterFromYawSeeds, RejectsInvalidInputs)
{
  const auto cloud = lShape();
  const auto empty = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  const auto no_seeds = factory_sim::registerFromYawSeeds(cloud, cloud, 0, 50, 0.05);
  ASSERT_FALSE(no_seeds);
  EXPECT_NE(no_seeds.error().find("yaw_seed_count"), std::string::npos) << no_seeds.error();
  EXPECT_FALSE(factory_sim::registerFromYawSeeds(cloud, cloud, 8, 0, 0.05));
  EXPECT_FALSE(factory_sim::registerFromYawSeeds(cloud, cloud, 8, 50, 0.0));
  EXPECT_FALSE(factory_sim::registerFromYawSeeds(nullptr, cloud, 8, 50, 0.05));
  auto only_nan = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  only_nan->push_back({ std::nanf(""), std::nanf(""), std::nanf("") });
  only_nan->is_dense = false;
  EXPECT_FALSE(factory_sim::registerFromYawSeeds(cloud, only_nan, 8, 50, 0.05));
  const auto halted = factory_sim::registerFromYawSeeds(cloud, cloud, 8, 50, 0.05, [] { return true; });
  ASSERT_FALSE(halted);
  EXPECT_NE(halted.error().find("halted"), std::string::npos) << halted.error();
  EXPECT_FALSE(factory_sim::registerFromYawSeeds(empty, cloud, 8, 50, 0.05));
  EXPECT_FALSE(factory_sim::registerFromYawSeeds(cloud, empty, 8, 50, 0.05));
}
