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

#include <memory>

#include "preprocess.h"

TEST(SnapshotTiming, ExplicitZeroTimeIsNotReplacedByAzimuth)
{
  Preprocess preprocess;
  preprocess.set(false, VELO16, 0.5, 1);
  preprocess.N_SCANS = 32;
  preprocess.time_unit = SEC;
  pcl::PointCloud<velodyne_ros::Point> input;
  for (int i = 0; i < 4; ++i) {
    velodyne_ros::Point p;
    p.x = i < 2 ? 2.0f : -2.0f;
    p.y = i % 2 == 0 ? 1.0f : -1.0f;
    p.z = 0.0f;
    p.intensity = 0.0f;
    p.time = 0.0f;
    p.ring = 0;
    input.push_back(p);
  }
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(input, *msg);
  msg->header.stamp.sec = 3;
  auto output = std::make_shared<PointCloudXYZI>();
  preprocess.process(msg, output);
  ASSERT_EQ(output->size(), input.size());
  for (const auto & p : output->points) {
    EXPECT_FLOAT_EQ(p.curvature, 0.0f);
  }
}
