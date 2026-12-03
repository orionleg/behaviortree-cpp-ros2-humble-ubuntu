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

#ifndef SMALL_GICP_RELOCALIZATION__FRAME_ALIGNMENT_HPP_
#define SMALL_GICP_RELOCALIZATION__FRAME_ALIGNMENT_HPP_

#include <Eigen/Geometry>

namespace small_gicp_relocalization
{
inline Eigen::Isometry3d initialMapToReference(
  bool prior_in_map, const Eigen::Isometry3d & initial_map_to_odom,
  const Eigen::Isometry3d & odom_to_sensor)
{
  if (prior_in_map) {
    return Eigen::Isometry3d::Identity();
  }
  return initial_map_to_odom * odom_to_sensor;
}

inline Eigen::Isometry3d composeMapToOdom(
  const Eigen::Isometry3d & map_to_reference, const Eigen::Isometry3d & reference_to_live,
  const Eigen::Isometry3d & live_to_sensor, const Eigen::Isometry3d & odom_to_sensor)
{
  return map_to_reference * reference_to_live * live_to_sensor * odom_to_sensor.inverse();
}

inline Eigen::Isometry3d composeCameraToOdom(
  const Eigen::Isometry3d & odom_to_sensor, const Eigen::Isometry3d & camera_to_sensor)
{
  return odom_to_sensor * camera_to_sensor.inverse();
}
}  // namespace small_gicp_relocalization
#endif  // SMALL_GICP_RELOCALIZATION__FRAME_ALIGNMENT_HPP_
