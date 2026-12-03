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

ROOT = Path(__file__).resolve().parents[2] / "pb_nav2_plugins"
SOURCE = (ROOT / "src" / "footprint_safe_global_planner.cpp").read_text(encoding="utf-8")
XML = (ROOT / "behavior_plugin.xml").read_text(encoding="utf-8")


def test_wrapper_projects_goal_before_delegating_without_rewriting_the_path():
    assert "projectGoalToSafePose(goal)" in SOURCE
    assert "delegate_->createPlan(start, safe_goal)" in SOURCE
    assert "return path;" in SOURCE
    assert "FootprintCollisionChecker" in SOURCE
    assert "checker.footprintCostAtPose(" in SOURCE
    assert "segmentSafe(previous, pose, center_cost_limit)" in SOURCE
    assert "segmentSafe(previous, safe_goal, center_cost_limit)" in SOURCE
    assert "if (center_cost_limit == 0)" in SOURCE
    assert "if (center_cost < 100) center_cost_limit = 100;" in SOURCE
    assert 'PlannerException("No footprint-safe goal candidate found")' in SOURCE


def test_wrapper_is_exported_as_a_global_planner():
    assert "FootprintSafeGlobalPlanner" in XML
    assert "base_class_type=\"nav2_core::GlobalPlanner\"" in XML
