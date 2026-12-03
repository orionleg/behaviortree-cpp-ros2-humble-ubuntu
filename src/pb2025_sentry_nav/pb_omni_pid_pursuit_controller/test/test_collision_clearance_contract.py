#!/usr/bin/env python3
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


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
CONTROLLER_SOURCE = PACKAGE_ROOT / "src" / "omni_pid_pursuit_controller.cpp"
NAV2_PARAMS = (
    PACKAGE_ROOT.parent
    / "pb2025_nav_bringup"
    / "config"
    / "simulation"
    / "rmul_2025"
    / "nav2_params.yaml"
)


def test_controller_checks_full_footprint_at_candidate_poses():
    source = CONTROLLER_SOURCE.read_text(encoding="utf-8")

    assert "footprint_collision_checker.hpp" in source
    assert "getRobotFootprint()" in source
    assert "footprintCostAtPose" in source
    assert "LETHAL_OBSTACLE" in source
    assert "max_center_cost" in source
    assert "costmap->worldToMap" in source
    assert "costmap->getCost" in source
    assert "LETHAL_OBSTACLE" in source
    assert "current_center_cost" in source
    assert "center_cost > current_center_cost" in source
    assert "escaping_current_inflation" in source
    assert "isFootprintInsideCostmap" in source
    assert "Safe-prefix clipped at costmap boundary" in source
    assert "footprint_cost >= collision_cost_threshold" not in source


def test_simulation_costmaps_use_collision_matching_rectangular_footprint():
    params = NAV2_PARAMS.read_text(encoding="utf-8")

    assert "width: 6" in params
    assert "height: 6" in params
    assert "footprint: \"[[0.25, 0.22], [0.25, -0.22], [-0.25, -0.22], [-0.25, 0.22]]\"" in params
    assert params.count("footprint_padding: 0.02") >= 2
    assert "max_center_cost: 100.0" in params
    assert "xy_goal_tolerance: 0.08" in params


def test_terminal_goal_projection_searches_only_footprint_safe_candidates():
    source = CONTROLLER_SOURCE.read_text(encoding="utf-8")
    assert "projectTerminalPoseToSafeGoal" in source
    assert "scoreClearanceCandidate(candidate)" in source
    assert "const double step = 0.05" in source
    assert "terminal_segment_safe && std::isfinite(scoreClearanceCandidate(candidate))" in source
    assert "return path;" in source


def test_terminal_projection_checks_a_swelled_path_segment_not_only_the_endpoint():
    source = CONTROLLER_SOURCE.read_text(encoding="utf-8")
    assert "terminal_segment_safe" in source
    assert "for (double segment_distance = 0.0" in source
    assert "scoreClearanceCandidate(segment_candidate)" in source
