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

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "gtest/gtest.h"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "pb_nav2_plugins/footprint_safe_global_planner.hpp"

namespace pb_nav2_plugins
{
namespace
{

// Only the delegate is substituted: all collision decisions execute production code
// against the real Nav2 costmap and collision checker.
class RecordingPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &, std::string, std::shared_ptr<tf2_ros::Buffer>,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override
  {
  }
  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    ++calls;
    received_start = start;
    received_goal = goal;
    if (connect_requested_goal) {
      result.header.frame_id = goal.header.frame_id;
      result.poses = {start, goal};
    }
    return result;
  }

  int calls{0};
  bool connect_requested_goal{false};
  geometry_msgs::msg::PoseStamped received_start;
  geometry_msgs::msg::PoseStamped received_goal;
  nav_msgs::msg::Path result;
};

// A real, in-memory Nav2 costmap, with no lifecycle activation or update thread.
class OfflineCostmap : public nav2_costmap_2d::Costmap2DROS
{
public:
  OfflineCostmap() : Costmap2DROS("planner_regression_costmap")
  {
    global_frame_ = "map";
    layered_costmap_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>("map", false, false);
    layered_costmap_->resizeMap(200, 200, 0.05, -5.0, -5.0);
    std::vector<geometry_msgs::msg::Point> footprint(4);
    footprint[0].x = 0.30;
    footprint[0].y = 0.20;
    footprint[1].x = 0.30;
    footprint[1].y = -0.20;
    footprint[2].x = -0.30;
    footprint[2].y = -0.20;
    footprint[3].x = -0.30;
    footprint[3].y = 0.20;
    setRobotFootprint(footprint);
  }
};

}  // namespace

class FootprintSafeGlobalPlannerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // Domain 232 leaves almost no Fast DDS participant-port headroom on repeats.
    rclcpp::InitOptions options;
    options.set_domain_id(42);
    rclcpp::init(0, nullptr, options);
  }

  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    costmap_ = std::make_shared<OfflineCostmap>();
    planner_.costmap_ros_ = costmap_;
    delegate_ = std::make_shared<RecordingPlanner>();
    planner_.delegate_ = delegate_;
  }

  geometry_msgs::msg::PoseStamped pose(double x = 0.025, double y = 0.025)
  {
    geometry_msgs::msg::PoseStamped result;
    result.header.frame_id = "map";
    result.pose.position.x = x;
    result.pose.position.y = y;
    result.pose.orientation.w = 1.0;
    return result;
  }

  bool footprintSafe(const geometry_msgs::msg::PoseStamped & candidate)
  {
    return planner_.footprintSafe(candidate);
  }

  void setCost(double x, double y, unsigned char cost)
  {
    unsigned int mx = 0, my = 0;
    ASSERT_TRUE(costmap_->getCostmap()->worldToMap(x, y, mx, my));
    costmap_->getCostmap()->setCost(mx, my, cost);
  }

  std::shared_ptr<OfflineCostmap> costmap_;
  std::shared_ptr<RecordingPlanner> delegate_;
  FootprintSafeGlobalPlanner planner_;
};

TEST_F(FootprintSafeGlobalPlannerTest, RejectsObstacleAtFootprintEdgeMidpoint)
{
  const auto candidate = pose();
  // The centre and all four vertices are free; only the middle of the front edge is blocked.
  setCost(0.325, 0.025, nav2_costmap_2d::LETHAL_OBSTACLE);
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(
    costmap_->getCostmap());
  ASSERT_GE(
    checker.footprintCostAtPose(
      candidate.pose.position.x, candidate.pose.position.y, 0.0, costmap_->getRobotFootprint()),
    nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_FALSE(footprintSafe(candidate));
}

TEST_F(FootprintSafeGlobalPlannerTest, FailsWithoutCallingDelegateWhenNoSafeCandidateExists)
{
  auto * map = costmap_->getCostmap();
  std::fill_n(
    map->getCharMap(), map->getSizeInCellsX() * map->getSizeInCellsY(),
    nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_THROW(planner_.createPlan(pose(-2.025, 0.025), pose()), nav2_core::PlannerException);
  EXPECT_EQ(delegate_->calls, 0);
}

TEST_F(FootprintSafeGlobalPlannerTest, LeavesFreeGoalUnchangedIncludingOrientationAndHeader)
{
  const auto start = pose(-2.025, 0.025);
  auto goal = pose(2.025, 0.025);
  goal.header.stamp.sec = 17;
  goal.header.stamp.nanosec = 123;
  goal.pose.orientation.z = 0.6;
  goal.pose.orientation.w = 0.8;
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, goal};

  EXPECT_EQ(planner_.createPlan(start, goal), delegate_->result);
  EXPECT_EQ(delegate_->calls, 1);
  EXPECT_EQ(delegate_->received_start, start);
  EXPECT_EQ(delegate_->received_goal, goal);
}

TEST_F(FootprintSafeGlobalPlannerTest, PreservesDelegateDetourRatherThanReplacingItWithStraightLine)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  setCost(0.025, 0.025, nav2_costmap_2d::LETHAL_OBSTACLE);
  delegate_->result.header.frame_id = "map";
  delegate_->result.header.stamp.sec = 42;
  delegate_->result.poses = {start, pose(-2.025, 1.025), pose(2.025, 1.025), goal};

  EXPECT_EQ(planner_.createPlan(start, goal), delegate_->result);
  EXPECT_EQ(delegate_->received_goal, goal);
  EXPECT_EQ(delegate_->calls, 1);
}

TEST_F(FootprintSafeGlobalPlannerTest, KeepsStrictCostLimitOnEntireFootprintEdge)
{
  for (const unsigned char cost : {99, 100, 253, 254, 255}) {
    setCost(0.325, 0.025, cost);
    EXPECT_EQ(footprintSafe(pose()), cost < 100) << "edge cost=" << static_cast<int>(cost);
  }
}

TEST_F(FootprintSafeGlobalPlannerTest, RejectsUnknownCentre)
{
  setCost(0.025, 0.025, nav2_costmap_2d::NO_INFORMATION);
  EXPECT_FALSE(footprintSafe(pose()));
}

TEST_F(FootprintSafeGlobalPlannerTest, RejectsNonFinitePoseBeforeCostmapConversion)
{
  for (const auto value :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()}) {
    for (size_t field = 0; field < 7; ++field) {
      auto candidate = pose();
      std::vector<double *> fields{&candidate.pose.position.x,    &candidate.pose.position.y,
                                   &candidate.pose.position.z,    &candidate.pose.orientation.x,
                                   &candidate.pose.orientation.y, &candidate.pose.orientation.z,
                                   &candidate.pose.orientation.w};
      *fields[field] = value;
      EXPECT_FALSE(footprintSafe(candidate)) << "field=" << field;
    }
  }
}

TEST_F(FootprintSafeGlobalPlannerTest, RejectsNonFiniteGoalWithoutCallingDelegate)
{
  auto goal = pose();
  goal.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(planner_.createPlan(pose(-2.025, 0.025), goal), nav2_core::PlannerException);
  EXPECT_EQ(delegate_->calls, 0);
}

TEST_F(FootprintSafeGlobalPlannerTest, RejectsFootprintOutsideMapEvenWhenCentreIsInside)
{
  EXPECT_FALSE(footprintSafe(pose(4.825, 0.025)));
}

TEST_F(FootprintSafeGlobalPlannerTest, RejectsCollisionBetweenSafeDelegateWaypoints)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  setCost(0.025, 0.025, nav2_costmap_2d::LETHAL_OBSTACLE);
  ASSERT_TRUE(footprintSafe(start));
  ASSERT_TRUE(footprintSafe(goal));
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, goal};

  EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
  EXPECT_EQ(delegate_->calls, 1);
}

TEST_F(FootprintSafeGlobalPlannerTest, ProjectsBlockedGoalToSafeCandidateBeforeDelegating)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose();
  setCost(0.325, 0.025, nav2_costmap_2d::LETHAL_OBSTACLE);
  delegate_->connect_requested_goal = true;

  const auto path = planner_.createPlan(start, goal);
  EXPECT_NE(delegate_->received_goal, goal);
  EXPECT_TRUE(footprintSafe(delegate_->received_goal));
  EXPECT_EQ(delegate_->received_goal.pose.orientation, goal.pose.orientation);
  EXPECT_EQ(path, delegate_->result);
}

TEST_F(FootprintSafeGlobalPlannerTest, RejectsUnsafeStartConnectionToDelegatePath)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  setCost(-1.025, 0.025, nav2_costmap_2d::LETHAL_OBSTACLE);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {pose(0.025, 0.025), goal};
  EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
}

TEST_F(FootprintSafeGlobalPlannerTest, RejectsUnsafeFinalConnectionToSelectedGoal)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  setCost(1.025, 0.025, nav2_costmap_2d::LETHAL_OBSTACLE);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, pose(0.025, 0.025)};
  EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
}

TEST_F(FootprintSafeGlobalPlannerTest, ChecksFootprintSweptDuringInPlaceRotation)
{
  const auto start = pose();
  auto goal = start;
  goal.pose.orientation.z = 1.0;
  goal.pose.orientation.w = 0.0;
  setCost(0.025, 0.325, nav2_costmap_2d::LETHAL_OBSTACLE);
  ASSERT_TRUE(footprintSafe(start));
  ASSERT_TRUE(footprintSafe(goal));
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, goal};
  EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
}

TEST_F(FootprintSafeGlobalPlannerTest, UsesPathFrameForUnstampedWaypointsWithoutChangingPath)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, goal};
  for (auto & waypoint : delegate_->result.poses) {
    waypoint.header.frame_id.clear();
  }
  EXPECT_EQ(planner_.createPlan(start, goal), delegate_->result);
}

TEST_F(FootprintSafeGlobalPlannerTest, LoadsActualPlannerPluginFromTestOverlay)
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  const std::string plugin = "pb_nav2_planners/FootprintSafeGlobalPlanner";
  auto instance = loader.createSharedInstance(plugin);
  ASSERT_NE(instance, nullptr);
  EXPECT_NE(dynamic_cast<FootprintSafeGlobalPlanner *>(instance.get()), nullptr);
  const auto library = loader.getClassLibraryPath(plugin);
  std::cout << "Loaded planner plugin: " << library << std::endl;
  EXPECT_EQ(
    library, ament_index_cpp::get_package_prefix("pb_nav2_plugins") +
               "/lib/libfootprint_safe_global_planner.so");
}

TEST_F(FootprintSafeGlobalPlannerTest, PathDoesNotApplySoftInflationTwiceToTheContour)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  // The padded physical contour crosses soft inflation; the centreline is free.
  setCost(0.025, 0.225, 219);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, goal};
  EXPECT_EQ(planner_.createPlan(start, goal), delegate_->result);
}

TEST_F(FootprintSafeGlobalPlannerTest, PathKeepsTheStrictCentrelineSoftCostLimit)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  setCost(0.025, 0.025, 100);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, goal};
  EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
}

TEST_F(FootprintSafeGlobalPlannerTest, PathRejectsHardAndUnknownObstacleAtContourEdgeMidpoint)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, goal};
  for (const auto cost : {nav2_costmap_2d::LETHAL_OBSTACLE, nav2_costmap_2d::NO_INFORMATION}) {
    setCost(0.025, 0.225, cost);
    EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
  }
}

TEST_F(FootprintSafeGlobalPlannerTest, PathRejectsContourOutsideMapBetweenFreeEndpoints)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, pose(4.825, 0.025), goal};
  EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
}

TEST_F(FootprintSafeGlobalPlannerTest, ReplanningAllowsOnlyAnInitialNonIncreasingSoftPrefix)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  for (const auto & cell : std::vector<std::pair<double, unsigned char>>{
         {-2.025, 125}, {-1.975, 115}, {-1.925, 105}, {-1.875, 95}}) {
    setCost(cell.first, 0.025, cell.second);
  }
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, pose(-1.875, 0.025), goal};
  EXPECT_EQ(planner_.createPlan(start, goal), delegate_->result);
}

TEST_F(FootprintSafeGlobalPlannerTest, EscapePrefixAllowsRasterCostRipplesBelowTheStartCost)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  setCost(-2.025, 0.025, 125);
  setCost(-1.975, 0.025, 105);
  setCost(-1.925, 0.025, 115);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, pose(-1.975, 0.025), pose(-1.925, 0.025), goal};
  EXPECT_EQ(planner_.createPlan(start, goal), delegate_->result);
}

TEST_F(FootprintSafeGlobalPlannerTest, EscapePrefixCannotExceedItsInitialCost)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  setCost(-2.025, 0.025, 125);
  setCost(-1.975, 0.025, 105);
  setCost(-1.925, 0.025, 126);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, pose(-1.975, 0.025), pose(-1.925, 0.025), goal};
  EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
}

TEST_F(FootprintSafeGlobalPlannerTest, EscapePrefixHandlesThresholdAndHighestSoftStartCosts)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, pose(-1.975, 0.025), goal};
  for (const unsigned char cost : {100, 253}) {
    setCost(-2.025, 0.025, cost);
    setCost(-1.975, 0.025, cost);
    EXPECT_EQ(planner_.createPlan(start, goal), delegate_->result);
  }
}

TEST_F(FootprintSafeGlobalPlannerTest, EscapePrefixAlwaysRejectsHardAndUnknownStartCenters)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, goal};
  for (const auto cost : {nav2_costmap_2d::LETHAL_OBSTACLE, nav2_costmap_2d::NO_INFORMATION}) {
    setCost(-2.025, 0.025, cost);
    EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
  }
}

TEST_F(FootprintSafeGlobalPlannerTest, EscapePermissionCannotReopenAfterReachingFreeSpace)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  setCost(-2.025, 0.025, 125);
  setCost(-1.925, 0.025, 110);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, pose(-1.975, 0.025), pose(-1.925, 0.025), goal};
  EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
}

TEST_F(FootprintSafeGlobalPlannerTest, EscapePrefixNeverPermitsHardOrUnknownFootprintCollisions)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  setCost(-2.025, 0.025, 125);
  delegate_->result.header.frame_id = "map";
  delegate_->result.poses = {start, goal};
  for (const auto cost : {nav2_costmap_2d::LETHAL_OBSTACLE, nav2_costmap_2d::NO_INFORMATION}) {
    setCost(-2.025, 0.225, cost);
    EXPECT_THROW(planner_.createPlan(start, goal), nav2_core::PlannerException);
  }
}

TEST_F(FootprintSafeGlobalPlannerTest, ActualSmacDelegateProducesUnchangedOfflineDetour)
{
  const auto start = pose(-2.025, 0.025);
  const auto goal = pose(2.025, 0.025);
  // A soft cost band steers the point-based Smac search away from the solid wall.
  // Its cost remains below the wrapper's unchanged strict limit of 100.
  for (double x = -0.975; x < 1.0; x += 0.05) {
    for (double y = -1.575; y < 1.6; y += 0.05) {
      setCost(x, y, 99);
    }
  }
  for (double x = -0.375; x < 0.4; x += 0.05) {
    for (double y = -0.975; y < 1.0; y += 0.05) {
      setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  auto parent = std::make_shared<rclcpp_lifecycle::LifecycleNode>("offline_smac_planner");
  parent->declare_parameter("Smac.cost_travel_multiplier", 20.0);
  parent->declare_parameter("Wrapper.delegate.cost_travel_multiplier", 20.0);
  auto tf = std::make_shared<tf2_ros::Buffer>(parent->get_clock());
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  auto smac = loader.createSharedInstance("nav2_smac_planner/SmacPlanner2D");
  smac->configure(parent, "Smac", tf, costmap_);
  smac->activate();
  const auto expected = smac->createPlan(start, goal);
  ASSERT_GT(expected.poses.size(), 2u);

  auto wrapper = loader.createSharedInstance("pb_nav2_planners/FootprintSafeGlobalPlanner");
  wrapper->configure(parent, "Wrapper", tf, costmap_);
  wrapper->activate();
  const auto actual = wrapper->createPlan(start, goal);
  ASSERT_EQ(actual.poses.size(), expected.poses.size());
  EXPECT_EQ(actual.header.frame_id, expected.header.frame_id);
  for (size_t i = 0; i < actual.poses.size(); ++i) {
    // Separate planning calls have different timestamps, not different geometry.
    EXPECT_EQ(actual.poses[i].pose, expected.poses[i].pose) << "waypoint=" << i;
  }
  EXPECT_TRUE(std::any_of(actual.poses.begin(), actual.poses.end(), [](const auto & waypoint) {
    return std::abs(waypoint.pose.position.y) > 1.2;
  }));
  wrapper->deactivate();
  wrapper->cleanup();
  smac->deactivate();
  smac->cleanup();
}

}  // namespace pb_nav2_plugins
