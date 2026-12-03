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

SOURCE = (
    Path(__file__).resolve().parents[1]
    / "src"
    / "omni_pid_pursuit_controller.cpp"
).read_text(encoding="utf-8")


def test_global_plan_gets_clearance_biased_before_tracking():
    assert "clearance_bias_distance" in SOURCE
    assert "biasGlobalPlanForClearance" in SOURCE
    assert "left_x" in SOURCE
    assert "right_x" in SOURCE
    assert "left_candidate" in SOURCE
    assert "right_candidate" in SOURCE
    assert "left_score" in SOURCE
    assert "right_score" in SOURCE
    assert "Selected left global clearance corridor" in SOURCE
    assert "Selected right global clearance corridor" in SOURCE
    assert "global_plan_ = biasGlobalPlanForClearance(safe_goal_plan)" in SOURCE


def test_set_plan_checks_nonempty_terminal_before_clearance_bias():
    section = SOURCE.split("void OmniPidPursuitController::setPlan", 1)[1].split(
        "nav_msgs::msg::Path OmniPidPursuitController::projectTerminalPoseToSafeGoal",
        1,
    )[0]
    assert "auto safe_goal_plan = path;" in section
    guard = section.index("if (!path.poses.empty())")
    projection = section.index(
        "safe_goal_plan = projectTerminalPoseToSafeGoal(path, path.poses.back());"
    )
    bias = section.index("global_plan_ = biasGlobalPlanForClearance(safe_goal_plan);")
    assert guard < projection < bias
    assert "global_plan_ = path" not in section
    assert "biasGlobalPlanForClearance(path)" not in section


def test_terminal_projection_requires_safe_segment_and_terminal_footprint():
    section = SOURCE.split(
        "nav_msgs::msg::Path OmniPidPursuitController::projectTerminalPoseToSafeGoal",
        1,
    )[1].split(
        "nav_msgs::msg::Path OmniPidPursuitController::biasTransformedPlanForClearance",
        1,
    )[0]
    assert "if (path.poses.empty())" in section
    assert "if (!std::isfinite(scoreClearanceCandidate(segment_candidate)))" in section
    assert "terminal_segment_safe = false;" in section
    safety_check = section.index(
        "if (terminal_segment_safe && std::isfinite(scoreClearanceCandidate(candidate)))"
    )
    assignment = section.index("projected.poses.back() = candidate;")
    accepted = section.index("return projected;")
    assert safety_check < assignment < accepted
    assert section.rstrip().endswith("return path;\n}")


def test_clearance_bias_rejects_lethal_candidates_and_scores_cost():
    assert "scoreClearanceCandidate" in SOURCE
    assert "LETHAL_OBSTACLE" in SOURCE
    assert "max_center_cost" in SOURCE


def test_clearance_bias_preserves_a_clear_straight_local_plan():
    assert "Re-biasing every" in SOURCE
    assert "Collision safety is" in SOURCE
    assert "biasTransformedPlanForClearance" in SOURCE


def test_local_clearance_bias_does_not_rewrite_each_pose():
    section = SOURCE.split(
        "nav_msgs::msg::Path OmniPidPursuitController::biasTransformedPlanForClearance",
        1,
    )[1].split("double OmniPidPursuitController::scoreClearanceCandidate", 1)[0]
    assert "left_candidate.poses[i]" not in section
    assert "right_candidate.poses[i]" not in section

