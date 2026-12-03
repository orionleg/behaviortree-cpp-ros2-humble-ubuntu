// Copyright 2026 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include "small_gicp_relocalization/frame_alignment.hpp"

TEST(FrameAlignment, MapPriorUsesIdentityReferenceWithoutDuplicatingStartupPose)
{
  Eigen::Isometry3d seed = Eigen::Isometry3d::Identity();
  seed.translation() << 1.2, -0.8, 0.3;
  seed.linear() = Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::Isometry3d sensor = Eigen::Isometry3d::Identity();
  sensor.translation() << 0.4, -0.2, 0.1;
  sensor.linear() = Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const auto reference = small_gicp_relocalization::initialMapToReference(true, seed, sensor);
  EXPECT_LT((reference.matrix() - Eigen::Isometry3d::Identity().matrix()).norm(), 1e-10);
  const auto legacy = small_gicp_relocalization::initialMapToReference(false, seed, sensor);
  EXPECT_LT((legacy.matrix() - (seed * sensor).matrix()).norm(), 1e-10);
}

TEST(FrameAlignment, ScanCorrectionIsComposedThroughSensorPose)
{
  Eigen::Isometry3d map_to_reference = Eigen::Isometry3d::Identity();
  map_to_reference.translation() << 0.0, 0.0, 0.28;
  map_to_reference.linear() = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::Isometry3d odom_to_sensor = Eigen::Isometry3d::Identity();
  odom_to_sensor.translation() << -3.4, 2.5, 0.28;
  odom_to_sensor.linear() = Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::Isometry3d expected = Eigen::Isometry3d::Identity();
  expected.translation() << 4.8, -3.5, 0.;
  Eigen::Isometry3d drift = Eigen::Isometry3d::Identity();
  drift.translation() << 0.4, -0.2, 0.05;
  drift.linear() = Eigen::AngleAxisd(0.04, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Isometry3d live_to_sensor =
    drift.inverse() * map_to_reference.inverse() * expected * odom_to_sensor;
  const auto result = small_gicp_relocalization::composeMapToOdom(
    map_to_reference, drift, live_to_sensor, odom_to_sensor);
  EXPECT_LT((result.matrix() - expected.matrix()).norm(), 1e-10);
  const auto aligned_cloud =
    small_gicp_relocalization::composeCameraToOdom(odom_to_sensor, live_to_sensor);
  EXPECT_LT(((aligned_cloud * live_to_sensor).matrix() - odom_to_sensor.matrix()).norm(), 1e-10);
}
