# Copyright 2026 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from pathlib import Path

SOURCE = (Path(__file__).resolve().parents[1] / "src" / "omni_pid_pursuit_controller.cpp").read_text(encoding="utf-8")
HEADER = (Path(__file__).resolve().parents[1] / "include" / "pb_omni_pid_pursuit_controller" / "omni_pid_pursuit_controller.hpp").read_text(encoding="utf-8")


def test_local_transformed_plan_keeps_geometry_before_collision_prefix():
    assert "biasTransformedPlanForClearance" in HEADER
    assert "biasTransformedPlanForClearance" in SOURCE
    compute = SOURCE.split("computeVelocityCommands", 1)[1]
    assert "biasTransformedPlanForClearance(transformed_plan)" in compute
    assert "getCollisionFreePrefix(clearance_plan" in compute

def test_safe_prefix_diagnostics_reports_vertex_cell_costs_not_nested_footprints():
    section = SOURCE.split("const double footprint_cost =", 1)[1]
    assert "costmap_->worldToMap" in section
    assert "costmap_->getCost" in section
    assert "footprintCostAtPose(\n          costmap_pose.pose.position.x + point.x" not in section


def test_transform_global_plan_stops_before_footprint_leaves_rolling_costmap():
    section = SOURCE.split(
        "nav_msgs::msg::Path OmniPidPursuitController::transformGlobalPlan",
        1,
    )[1].split(
        "std::unique_ptr<geometry_msgs::msg::PointStamped>",
        1,
    )[0]
    assert "getRobotFootprint()" in section
    assert "isFootprintInsideCostmap(costmap_pose, footprint)" in section
    assert "Footprint leaves rolling costmap" in section



def test_safe_prefix_classifies_costmap_boundary_as_clipping():
    assert "isFootprintInsideCostmap" in SOURCE
    assert "Safe-prefix clipped at costmap boundary" in SOURCE
