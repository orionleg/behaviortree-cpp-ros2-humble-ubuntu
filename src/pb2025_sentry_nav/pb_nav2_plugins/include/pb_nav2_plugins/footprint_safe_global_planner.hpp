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

#ifndef PB_NAV2_PLUGINS__FOOTPRINT_SAFE_GLOBAL_PLANNER_HPP_
#define PB_NAV2_PLUGINS__FOOTPRINT_SAFE_GLOBAL_PLANNER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "nav2_core/global_planner.hpp"
#include "pluginlib/class_loader.hpp"

namespace pb_nav2_plugins
{

class FootprintSafeGlobalPlanner final : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  friend class FootprintSafeGlobalPlannerTest;

  bool centerSafe(const geometry_msgs::msg::PoseStamped & pose) const;
  bool footprintSafe(const geometry_msgs::msg::PoseStamped & pose) const;
  bool poseSafe(
    const geometry_msgs::msg::PoseStamped & pose, unsigned char footprint_cost_limit,
    unsigned int center_cost_limit = 100) const;
  bool segmentSafe(
    const geometry_msgs::msg::PoseStamped & from, const geometry_msgs::msg::PoseStamped & to) const;
  bool segmentSafe(
    const geometry_msgs::msg::PoseStamped & from, const geometry_msgs::msg::PoseStamped & to,
    unsigned int & center_cost_limit) const;
  geometry_msgs::msg::PoseStamped projectGoalToSafePose(
    const geometry_msgs::msg::PoseStamped & goal) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr parent_;
  std::string name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::GlobalPlanner>> loader_;
  nav2_core::GlobalPlanner::Ptr delegate_;
  std::vector<double> footprint_;
  double endpoint_step_{0.05};
};

}  // namespace pb_nav2_plugins

#endif
