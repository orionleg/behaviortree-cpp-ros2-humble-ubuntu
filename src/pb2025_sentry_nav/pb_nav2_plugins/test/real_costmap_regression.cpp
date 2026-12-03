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

// Captured-map navigation regression, registered in CTest and also replayable
// independently. It must exercise the original Smac route and parameters rather
// than treating rejection alone as navigation success.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "nlohmann/json.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "pb_nav2_plugins/footprint_safe_global_planner.hpp"
#include "tf2/utils.h"

namespace pb_nav2_plugins
{
using Json = nlohmann::json;

class SnapshotCostmap : public nav2_costmap_2d::Costmap2DROS
{
public:
  explicit SnapshotCostmap(const Json & snapshot) : Costmap2DROS("snapshot_costmap")
  {
    global_frame_ = snapshot.at("frame");
    layered_costmap_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>(global_frame_, false, false);
    layered_costmap_->resizeMap(
      snapshot.at("size_x"), snapshot.at("size_y"), snapshot.at("resolution"),
      snapshot.at("origin_x"), snapshot.at("origin_y"));
    const auto data = snapshot.at("data").get<std::vector<unsigned char>>();
    if (data.size() != getCostmap()->getSizeInCellsX() * getCostmap()->getSizeInCellsY()) {
      throw std::runtime_error("Snapshot byte count does not match dimensions");
    }
    std::copy(data.begin(), data.end(), getCostmap()->getCharMap());
    if (snapshot.contains("footprint")) {
      // Captures contain getRobotFootprint(): already padded, including the
      // original transport's floating-point representation. Do not pad twice.
      std::vector<geometry_msgs::msg::Point> captured;
      for (const auto & vertex : snapshot.at("footprint")) {
        geometry_msgs::msg::Point point;
        point.x = vertex[0].get<double>();
        point.y = vertex[1].get<double>();
        captured.push_back(point);
      }
      footprint_padding_ = 0.0;
      setRobotFootprint(captured);
      return;
    }
    // Exact configured rectangle (.25,.22), with the original .02 Nav2 padding.
    std::vector<geometry_msgs::msg::Point> footprint(4);
    footprint[0].x = 0.25;
    footprint[0].y = 0.22;
    footprint[1].x = 0.25;
    footprint[1].y = -0.22;
    footprint[2].x = -0.25;
    footprint[2].y = -0.22;
    footprint[3].x = -0.25;
    footprint[3].y = 0.22;
    footprint_padding_ = 0.02;
    setRobotFootprint(footprint);
  }
};

class FootprintSafeGlobalPlannerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::InitOptions options;
    options.set_domain_id(43);
    rclcpp::init(0, nullptr, options);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  geometry_msgs::msg::PoseStamped pose(double x, double y, double yaw = 0.0)
  {
    geometry_msgs::msg::PoseStamped result;
    result.header.frame_id = "map";
    result.pose.position.x = x;
    result.pose.position.y = y;
    result.pose.orientation.z = std::sin(yaw * 0.5);
    result.pose.orientation.w = std::cos(yaw * 0.5);
    return result;
  }

  Json costs(const geometry_msgs::msg::PoseStamped & p)
  {
    auto * map = costmap_->getCostmap();
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(map);
    const auto & pos = p.pose.position;
    const double yaw = tf2::getYaw(p.pose.orientation);
    unsigned int mx = 0, my = 0;
    int center = -1;
    if (map->worldToMap(pos.x, pos.y, mx, my)) center = map->getCost(mx, my);
    const double edge = checker.footprintCostAtPose(pos.x, pos.y, yaw, costmap_->getRobotFootprint());
    Json result{{"x", pos.x}, {"y", pos.y}, {"yaw", yaw}, {"center_cost", center},
                {"footprint_cost", edge}, {"safe", planner_.footprintSafe(p)},
                {"path_safe", planner_.poseSafe(p, nav2_costmap_2d::LETHAL_OBSTACLE)}};
    Json edges = Json::array();
    std::vector<std::pair<unsigned int, unsigned int>> vertices;
    for (const auto & v : costmap_->getRobotFootprint()) {
      unsigned int vx = 0, vy = 0;
      if (!map->worldToMap(
            pos.x + std::cos(yaw) * v.x - std::sin(yaw) * v.y,
            pos.y + std::sin(yaw) * v.x + std::cos(yaw) * v.y, vx, vy)) {
        return result;
      }
      vertices.emplace_back(vx, vy);
    }
    for (size_t i = 0; i < vertices.size(); ++i) {
      const auto a = vertices[i];
      const auto b = vertices[(i + 1) % vertices.size()];
      edges.push_back(checker.lineCost(a.first, b.first, a.second, b.second));
    }
    result["edges"] = edges;
    return result;
  }

  Json inspect(const geometry_msgs::msg::PoseStamped & start, const nav_msgs::msg::Path & path,
               const geometry_msgs::msg::PoseStamped & goal)
  {
    Json result{{"start", costs(start)}, {"goal", costs(goal)}, {"waypoints", path.poses.size()}};
    Json failures = Json::array();
    Json waypoints = Json::array();
    size_t total_samples = 0, soft_footprint_samples = 0, hard_collision_samples = 0;
    int max_center = -1;
    double max_edge = -1.0;
    for (size_t i = 0; i < path.poses.size(); ++i) {
      auto item = costs(path.poses[i]);
      item["index"] = i;
      item["same_position_yaw_zero"] = costs(
        pose(path.poses[i].pose.position.x, path.poses[i].pose.position.y));
      waypoints.push_back(item);
    }
    double radius = 0.0;
    for (const auto & v : costmap_->getRobotFootprint()) {
      radius = std::max(radius, std::hypot(v.x, v.y));
    }
    auto from = start;
    auto poses = path.poses;
    poses.push_back(goal);
    for (size_t index = 0; index < poses.size(); ++index) {
      const auto & to = poses[index];
      const double yaw = tf2::getYaw(from.pose.orientation);
      const double delta = std::remainder(tf2::getYaw(to.pose.orientation) - yaw, 2.0 * M_PI);
      const double dx = to.pose.position.x - from.pose.position.x;
      const double dy = to.pose.position.y - from.pose.position.y;
      const auto samples = static_cast<size_t>(std::max(
        1.0, std::ceil((std::hypot(dx, dy) + radius * std::abs(delta)) /
                       (costmap_->getCostmap()->getResolution() * 0.5))));
      bool sampled_safe = true;
      for (size_t j = 0; j <= samples; ++j) {
        const double t = static_cast<double>(j) / samples;
        const auto sample = pose(from.pose.position.x + t * dx, from.pose.position.y + t * dy,
                                 yaw + t * delta);
        auto item = costs(sample);
        ++total_samples;
        const int center = item["center_cost"].get<int>();
        const double edge = item["footprint_cost"].get<double>();
        max_center = std::max(max_center, center);
        max_edge = std::max(max_edge, edge);
        if (edge >= 100.0 && edge < nav2_costmap_2d::LETHAL_OBSTACLE) ++soft_footprint_samples;
        if (center < 0 || center >= 100 || edge < 0.0 ||
            edge >= nav2_costmap_2d::LETHAL_OBSTACLE) ++hard_collision_samples;
        if (!item["path_safe"].get<bool>() && sampled_safe) {
          item["segment"] = index;
          item["sample"] = j;
          item["samples"] = samples;
          item["from"] = costs(from);
          item["to"] = costs(to);
          item["same_sample_yaw_zero"] = costs(pose(sample.pose.position.x, sample.pose.position.y));
          item["stage"] = index == 0 ? "start_connection" :
            (index == path.poses.size() ? "goal_connection" : "path_segment");
          failures.push_back(item);
          sampled_safe = false;
        }
      }
      EXPECT_EQ(sampled_safe, planner_.segmentSafe(from, to)) << "segment=" << index;
      from = to;
    }
    result["sample_summary"] = {{"total_samples", total_samples},
      {"soft_footprint_samples", soft_footprint_samples},
      {"center_not_below_100_or_footprint_lethal_unknown_outside", hard_collision_samples},
      {"max_center_cost", max_center}, {"max_footprint_cost", max_edge}};
    result["failed_segments"] = failures;
    result["path"] = waypoints;
    return result;
  }

  void replay(double goal_y)
  {
    ASSERT_NE(std::getenv("PB_COSTMAP_SNAPSHOT"), nullptr);
    std::ifstream input(std::getenv("PB_COSTMAP_SNAPSHOT"));
    Json snapshot;
    input >> snapshot;
    costmap_ = std::make_shared<SnapshotCostmap>(snapshot);
    auto parent = std::make_shared<rclcpp_lifecycle::LifecycleNode>("real_costmap_regression");
    // These are live values, not the unforwarded values at GridBased.* in YAML.
    parent->declare_parameter("GridBased.delegate.cost_travel_multiplier", 1.0);
    parent->declare_parameter("GridBased.delegate.allow_unknown", true);
    parent->declare_parameter("GridBased.delegate.tolerance", 0.125);
    parent->declare_parameter("GridBased.endpoint_step", 0.05);
    auto tf = std::make_shared<tf2_ros::Buffer>(parent->get_clock());
    planner_.configure(parent, "GridBased", tf, costmap_);
    planner_.activate();
    const auto start = pose(1.25, 6.75);
    const auto requested = pose(5.988, goal_y);
    const auto selected = planner_.projectGoalToSafePose(requested);
    const auto path = planner_.delegate_->createPlan(start, selected);
    ASSERT_GT(path.poses.size(), 2u);
    auto report = inspect(start, path, selected);
    report["effective_footprint"] = Json::array();
    for (const auto & v : costmap_->getRobotFootprint()) {
      report["effective_footprint"].push_back({v.x, v.y});
    }
    // Isolate smoothing as a cause; this diagnostic never replaces acceptance
    // or changes the production delegate parameters above.
    pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
    auto unsmoothed = loader.createSharedInstance("nav2_smac_planner/SmacPlanner2D");
    parent->declare_parameter("Diagnostic.cost_travel_multiplier", 1.0);
    parent->declare_parameter("Diagnostic.allow_unknown", true);
    parent->declare_parameter("Diagnostic.tolerance", 0.125);
    parent->declare_parameter("Diagnostic.smoother.max_iterations", 0);
    unsmoothed->configure(parent, "Diagnostic", tf, costmap_);
    unsmoothed->activate();
    report["unsmoothed_diagnostic_only"] = inspect(
      start, unsmoothed->createPlan(start, selected), selected);
    unsmoothed->deactivate();
    unsmoothed->cleanup();
    report["requested_goal"] = costs(requested);
    report["snapshot_capture_start"] = snapshot.at("start");
    report["snapshot_bytes_unchanged_by_smac"] =
      std::equal(snapshot["data"].begin(), snapshot["data"].end(),
                 costmap_->getCostmap()->getCharMap(),
                 [](const Json & a, unsigned char b) { return a.get<int>() == b; });
    EXPECT_TRUE(report["snapshot_bytes_unchanged_by_smac"].get<bool>());
    report["runtime_library_mappings"] = Json::array();
    std::ifstream maps("/proc/self/maps");
    std::string line;
    while (std::getline(maps, line)) {
      if (line.find("libnav2_smac_planner_2d.so") != std::string::npos ||
          line.find("libnav2_costmap_2d_core.so") != std::string::npos ||
          line.find("libfootprint_safe_global_planner.so") != std::string::npos ||
          line.find("libtf2.so") != std::string::npos) {
        report["runtime_library_mappings"].push_back(line);
      }
    }
    std::cout << "REAL_COSTMAP_REPORT " << report.dump() << std::endl;
    // This tests the originally required first navigation, not merely rejection.
    EXPECT_NO_THROW(planner_.createPlan(start, requested));
    planner_.deactivate();
    planner_.cleanup();
  }

  void replayCapturedReplanningPrefix(int capture)
  {
    replayCapturedReplanningFile("replanning_prefix_" + std::to_string(capture) + ".json");
  }

  void replayCapturedReplanningFile(const std::string & name)
  {
    ASSERT_NE(std::getenv("PB_COSTMAP_SNAPSHOT"), nullptr);
    const auto original = std::string(std::getenv("PB_COSTMAP_SNAPSHOT"));
    const auto file = original.substr(0, original.find_last_of('/') + 1) + name;
    std::ifstream input(file);
    ASSERT_TRUE(input.good()) << file;
    Json snapshot;
    input >> snapshot;
    costmap_ = std::make_shared<SnapshotCostmap>(snapshot);
    const auto stored = snapshot["data"].get<std::vector<unsigned char>>();
    auto parent = std::make_shared<rclcpp_lifecycle::LifecycleNode>("replanning_prefix_regression");
    parent->declare_parameter("GridBased.delegate.cost_travel_multiplier", 1.0);
    parent->declare_parameter("GridBased.delegate.allow_unknown", true);
    parent->declare_parameter("GridBased.delegate.tolerance", 0.125);
    auto tf = std::make_shared<tf2_ros::Buffer>(parent->get_clock());
    planner_.configure(parent, "GridBased", tf, costmap_);
    planner_.activate();
    const auto footprint = costmap_->getRobotFootprint();
    ASSERT_EQ(footprint.size(), snapshot.at("footprint").size());
    for (size_t i = 0; i < footprint.size(); ++i) {
      EXPECT_DOUBLE_EQ(footprint[i].x, snapshot["footprint"][i][0].get<double>());
      EXPECT_DOUBLE_EQ(footprint[i].y, snapshot["footprint"][i][1].get<double>());
    }
    auto decode = [&](const Json & values) {
        geometry_msgs::msg::PoseStamped p;
        p.header.frame_id = "map";
        p.pose.position.x = values[0]; p.pose.position.y = values[1]; p.pose.position.z = values[2];
        p.pose.orientation.x = values[3]; p.pose.orientation.y = values[4];
        p.pose.orientation.z = values[5]; p.pose.orientation.w = values[6];
        return p;
      };
    const auto start = decode(snapshot["start_pose"]);
    const auto goal = decode(snapshot["goal_pose"]);
    nav_msgs::msg::Path captured;
    captured.header.frame_id = "map";
    for (const auto & item : snapshot["path"]) captured.poses.push_back(decode(item));
    const auto direct = planner_.delegate_->createPlan(start, goal);
    ASSERT_GT(direct.poses.size(), 2u);
    const auto initial = costs(start);
    ASSERT_GE(initial["center_cost"].get<int>(), 100);
    ASSERT_LT(initial["center_cost"].get<int>(), nav2_costmap_2d::LETHAL_OBSTACLE);
    ASSERT_LT(initial["footprint_cost"].get<double>(), nav2_costmap_2d::LETHAL_OBSTACLE);
    // Validate both recorded geometry and a fresh real Smac route, without
    // replacing full padded-footprint samples with a point-only surrogate.
    unsigned int ceiling = 0;
    auto previous = start;
    size_t segment = 0;
    for (const auto & p : captured.poses) {
      EXPECT_TRUE(planner_.segmentSafe(previous, p, ceiling))
        << "capture=" << name << " recorded segment=" << segment;
      previous = p;
      ++segment;
    }
    EXPECT_TRUE(planner_.segmentSafe(previous, goal, ceiling)) << name;
    auto physical_previous = start;
    const auto start_cost = initial["center_cost"].get<unsigned int>();
    double radius = 0.0;
    for (const auto & v : footprint) radius = std::max(radius, std::hypot(v.x, v.y));
    bool exited = false;
    unsigned int previous_cost = start_cost;
    size_t cost_ripples = 0, sample_count = 0;
    auto recorded = captured.poses;
    recorded.push_back(goal);
    for (const auto & p : recorded) {
      const auto yaw = tf2::getYaw(physical_previous.pose.orientation);
      const auto delta = std::remainder(tf2::getYaw(p.pose.orientation) - yaw, 2.0 * M_PI);
      const double dx = p.pose.position.x - physical_previous.pose.position.x;
      const double dy = p.pose.position.y - physical_previous.pose.position.y;
      const auto count = static_cast<size_t>(std::max(1.0, std::ceil(
        (std::hypot(dx, dy) + radius * std::abs(delta)) /
        (costmap_->getCostmap()->getResolution() * 0.5))));
      for (size_t j = 0; j <= count; ++j) {
        const auto t = static_cast<double>(j) / count;
        const auto sample = pose(physical_previous.pose.position.x + t * dx,
          physical_previous.pose.position.y + t * dy, yaw + t * delta);
        ASSERT_TRUE(planner_.poseSafe(sample, nav2_costmap_2d::LETHAL_OBSTACLE, 254))
          << name << " physical sample=" << sample_count;
        const auto sample_cost = costs(sample)["center_cost"].get<unsigned int>();
        if (exited) {
          EXPECT_LT(sample_cost, 100u) << name;
        } else {
          EXPECT_LE(sample_cost, start_cost) << name;
          if (sample_cost > previous_cost) ++cost_ripples;
          if (sample_cost < 100) exited = true;
        }
        previous_cost = sample_cost;
        ++sample_count;
      }
      physical_previous = p;
    }
    EXPECT_TRUE(exited) << name;
    if (name.find("soft_exit") != std::string::npos) {
      EXPECT_GT(cost_ripples, 0u);
    }
    std::cout << "CAPTURED_PREFIX_REPORT " << Json({{"capture", name},
      {"start_cost", start_cost}, {"cost_ripples", cost_ripples},
      {"sample_count", sample_count}, {"exited", exited}}).dump() << std::endl;
    EXPECT_NO_THROW({
      const auto accepted = planner_.createPlan(start, goal);
      ASSERT_EQ(accepted.poses.size(), direct.poses.size());
      for (size_t i = 0; i < direct.poses.size(); ++i) EXPECT_EQ(accepted.poses[i].pose, direct.poses[i].pose);
    }) << "capture=" << name;
    EXPECT_TRUE(std::equal(stored.begin(), stored.end(), costmap_->getCostmap()->getCharMap()));
    planner_.deactivate();
    planner_.cleanup();
  }

  std::shared_ptr<SnapshotCostmap> costmap_;
  FootprintSafeGlobalPlanner planner_;
};

TEST_F(FootprintSafeGlobalPlannerTest, Real2027CostmapFirstPatrolIsNavigable)
{
  replay(3.988);
}

TEST_F(FootprintSafeGlobalPlannerTest, Real2027CostmapSecondPatrolFromOriginalStartIsNavigable)
{
  replay(4.788);
}

TEST_F(FootprintSafeGlobalPlannerTest, CapturedReplanningPrefixesCanExitSoftInflation)
{
  for (int i = 1; i <= 4; ++i) replayCapturedReplanningPrefix(i);
}

TEST_F(FootprintSafeGlobalPlannerTest, CapturedSmacSoftExitsWithSubStartCostRipplesStayNavigable)
{
  replayCapturedReplanningFile("replanning_soft_exit_1.json");
  replayCapturedReplanningFile("replanning_soft_exit_2.json");
}

}  // namespace pb_nav2_plugins
