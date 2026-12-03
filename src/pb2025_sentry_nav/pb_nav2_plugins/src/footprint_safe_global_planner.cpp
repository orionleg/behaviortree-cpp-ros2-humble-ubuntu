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

#include "pb_nav2_plugins/footprint_safe_global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

namespace pb_nav2_plugins
{
namespace
{

bool finitePose(const geometry_msgs::msg::Pose & pose)
{
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && std::isfinite(q.x) &&
         std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w);
}

}  // namespace

void FootprintSafeGlobalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  parent_ = parent;
  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  auto node = parent_.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock planner node");
  }
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".delegate", rclcpp::ParameterValue("nav2_smac_planner/SmacPlanner2D"));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".endpoint_step", rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".footprint",
    rclcpp::ParameterValue(
      std::vector<double>{0.27, 0.24, 0.27, -0.24, -0.27, -0.24, -0.27, 0.24}));
  std::string delegate;
  node->get_parameter(name_ + ".delegate", delegate);
  node->get_parameter(name_ + ".endpoint_step", endpoint_step_);
  node->get_parameter(name_ + ".footprint", footprint_);
  loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::GlobalPlanner>>(
    "nav2_core", "nav2_core::GlobalPlanner");
  delegate_ = loader_->createSharedInstance(delegate);
  delegate_->configure(parent_, name_ + ".delegate", tf_, costmap_ros_);
}

void FootprintSafeGlobalPlanner::cleanup()
{
  if (delegate_) delegate_->cleanup();
  delegate_.reset();
  loader_.reset();
  costmap_ros_.reset();
  tf_.reset();
}

void FootprintSafeGlobalPlanner::activate()
{
  if (delegate_) delegate_->activate();
}

void FootprintSafeGlobalPlanner::deactivate()
{
  if (delegate_) delegate_->deactivate();
}

bool FootprintSafeGlobalPlanner::centerSafe(const geometry_msgs::msg::PoseStamped & pose) const
{
  if (!costmap_ros_ || !finitePose(pose.pose)) return false;
  geometry_msgs::msg::PoseStamped costmap_pose;
  if (pose.header.frame_id != costmap_ros_->getGlobalFrameID()) {
    if (!tf_) return false;
    try {
      tf_->transform(
        pose, costmap_pose, costmap_ros_->getGlobalFrameID(), tf2::durationFromSec(0.1));
    } catch (const tf2::TransformException &) {
      return false;
    }
  } else {
    costmap_pose = pose;
  }
  if (!finitePose(costmap_pose.pose)) return false;
  unsigned int mx, my;
  auto * costmap = costmap_ros_->getCostmap();
  if (!costmap->worldToMap(costmap_pose.pose.position.x, costmap_pose.pose.position.y, mx, my))
    return false;
  const auto cost = costmap->getCost(mx, my);
  return cost != nav2_costmap_2d::NO_INFORMATION && cost < nav2_costmap_2d::LETHAL_OBSTACLE;
}

bool FootprintSafeGlobalPlanner::footprintSafe(const geometry_msgs::msg::PoseStamped & pose) const
{
  // Endpoint clearance remains strict over both centre and padded contour.
  return poseSafe(pose, 100);
}

bool FootprintSafeGlobalPlanner::poseSafe(
  const geometry_msgs::msg::PoseStamped & pose, unsigned char footprint_cost_limit,
  unsigned int center_cost_limit) const
{
  if (!costmap_ros_ || !finitePose(pose.pose)) return false;
  geometry_msgs::msg::PoseStamped costmap_pose;
  if (pose.header.frame_id != costmap_ros_->getGlobalFrameID()) {
    if (!tf_) return false;
    try {
      tf_->transform(
        pose, costmap_pose, costmap_ros_->getGlobalFrameID(), tf2::durationFromSec(0.1));
    } catch (const tf2::TransformException &) {
      return false;
    }
  } else {
    costmap_pose = pose;
  }
  if (!finitePose(costmap_pose.pose)) return false;
  auto * costmap = costmap_ros_->getCostmap();
  const auto footprint = costmap_ros_->getRobotFootprint();
  if (footprint.empty()) return false;
  const double yaw = tf2::getYaw(costmap_pose.pose.orientation);
  if (!std::isfinite(yaw)) return false;
  auto cell_safe = [&](double x, double y) {
    unsigned int mx = 0, my = 0;
    if (!costmap->worldToMap(x, y, mx, my)) return false;
    const auto value = costmap->getCost(mx, my);
    return value < nav2_costmap_2d::LETHAL_OBSTACLE && value < center_cost_limit;
  };
  if (!cell_safe(costmap_pose.pose.position.x, costmap_pose.pose.position.y)) return false;
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap);
  const double footprint_cost = checker.footprintCostAtPose(
    costmap_pose.pose.position.x, costmap_pose.pose.position.y, yaw, footprint);
  // Unknown / outside and physical obstacle cells remain forbidden for either use.
  return footprint_cost >= 0.0 && footprint_cost < footprint_cost_limit;
}

geometry_msgs::msg::PoseStamped FootprintSafeGlobalPlanner::projectGoalToSafePose(
  const geometry_msgs::msg::PoseStamped & goal) const
{
  std::vector<std::pair<double, double>> offsets;
  for (int ix = -30; ix <= 30; ++ix) {
    for (int iy = -30; iy <= 30; ++iy) {
      offsets.emplace_back(ix * endpoint_step_, iy * endpoint_step_);
    }
  }
  std::sort(offsets.begin(), offsets.end(), [](const auto & a, const auto & b) {
    return std::hypot(a.first, a.second) < std::hypot(b.first, b.second);
  });
  for (const auto & offset : offsets) {
    auto candidate = goal;
    candidate.pose.position.x += offset.first;
    candidate.pose.position.y += offset.second;
    if (centerSafe(candidate) && footprintSafe(candidate)) return candidate;
  }
  throw nav2_core::PlannerException("No footprint-safe goal candidate found");
}

bool FootprintSafeGlobalPlanner::segmentSafe(
  const geometry_msgs::msg::PoseStamped & from, const geometry_msgs::msg::PoseStamped & to) const
{
  unsigned int center_cost_limit = 100;
  return segmentSafe(from, to, center_cost_limit);
}

bool FootprintSafeGlobalPlanner::segmentSafe(
  const geometry_msgs::msg::PoseStamped & from, const geometry_msgs::msg::PoseStamped & to,
  unsigned int & center_cost_limit) const
{
  if (!costmap_ros_ || !finitePose(from.pose) || !finitePose(to.pose)) return false;
  auto first = from;
  auto last = to;
  const auto frame = costmap_ros_->getGlobalFrameID();
  for (auto * pose : {&first, &last}) {
    if (pose->header.frame_id != frame) {
      if (!tf_) return false;
      try {
        *pose = tf_->transform(*pose, frame, tf2::durationFromSec(0.1));
      } catch (const tf2::TransformException &) {
        return false;
      }
    }
  }
  if (!finitePose(first.pose) || !finitePose(last.pose)) return false;
  const double yaw = tf2::getYaw(first.pose.orientation);
  const double delta_yaw = std::remainder(tf2::getYaw(last.pose.orientation) - yaw, 2.0 * M_PI);
  const double dx = last.pose.position.x - first.pose.position.x;
  const double dy = last.pose.position.y - first.pose.position.y;
  double radius = 0.0;
  for (const auto & point : costmap_ros_->getRobotFootprint()) {
    radius = std::max(radius, std::hypot(point.x, point.y));
  }
  // Bound both translation and the farthest footprint vertex's rotation to half a cell.
  const double travel = std::hypot(dx, dy) + radius * std::abs(delta_yaw);
  const double step = costmap_ros_->getCostmap()->getResolution() * 0.5;
  if (!std::isfinite(travel) || !std::isfinite(yaw) || step <= 0.0) return false;
  const auto samples = static_cast<size_t>(std::max(1.0, std::ceil(travel / step)));
  for (size_t i = 0; i <= samples; ++i) {
    const double ratio = static_cast<double>(i) / samples;
    auto candidate = first;
    candidate.pose.position.x += ratio * dx;
    candidate.pose.position.y += ratio * dy;
    candidate.pose.orientation.x = 0.0;
    candidate.pose.orientation.y = 0.0;
    candidate.pose.orientation.z = std::sin((yaw + ratio * delta_yaw) * 0.5);
    candidate.pose.orientation.w = std::cos((yaw + ratio * delta_yaw) * 0.5);
    auto * costmap = costmap_ros_->getCostmap();
    unsigned int mx = 0, my = 0;
    if (!costmap->worldToMap(
        candidate.pose.position.x, candidate.pose.position.y, mx, my)) return false;
    const auto center_cost = costmap->getCost(mx, my);
    // Match the controller's escape contract: never exceed the actual start's
    // cost before exiting inflation. Raster cost can ripple while clearance
    // grows, so this is a fixed start ceiling, not a running sample minimum.
    // Zero is a one-shot uninitialized sentinel, distinct from valid ceilings.
    if (center_cost_limit == 0) {
      center_cost_limit = std::max(100u, static_cast<unsigned int>(center_cost) + 1);
    }
    if (!poseSafe(candidate, nav2_costmap_2d::LETHAL_OBSTACLE, center_cost_limit)) return false;
    // Leaving the contiguous prefix is irreversible within this request. Hard,
    // unknown and outside collisions are rejected even while escaping.
    if (center_cost < 100) center_cost_limit = 100;
  }
  return true;
}

nav_msgs::msg::Path FootprintSafeGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal)
{
  const auto safe_goal = projectGoalToSafePose(goal);
  auto node = parent_.lock();
  RCLCPP_INFO(
    node ? node->get_logger() : rclcpp::get_logger("footprint_safe_global_planner"),
    "Planning to safe goal: requested=(%.3f, %.3f) selected=(%.3f, %.3f)", goal.pose.position.x,
    goal.pose.position.y, safe_goal.pose.position.x, safe_goal.pose.position.y);
  const auto path = delegate_->createPlan(start, safe_goal);
  auto previous = start;
  // First sample establishes the start cost, never permitting lethal or unknown.
  // This local state cannot survive a planning request or reopen after its exit.
  unsigned int center_cost_limit = 0;
  for (auto pose : path.poses) {
    if (pose.header.frame_id.empty()) pose.header.frame_id = path.header.frame_id;
    if (!segmentSafe(previous, pose, center_cost_limit)) {
      throw nav2_core::PlannerException("Delegate path is not footprint-safe");
    }
    previous = pose;
  }
  if (!path.poses.empty() && !segmentSafe(previous, safe_goal, center_cost_limit)) {
    throw nav2_core::PlannerException("Delegate goal connection is not footprint-safe");
  }
  return path;
}

}  // namespace pb_nav2_plugins

PLUGINLIB_EXPORT_CLASS(pb_nav2_plugins::FootprintSafeGlobalPlanner, nav2_core::GlobalPlanner)
