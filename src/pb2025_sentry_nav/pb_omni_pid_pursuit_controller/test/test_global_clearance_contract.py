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


PARAMS = Path(__file__).resolve().parents[2] / "pb2025_nav_bringup" / "config" / "simulation" / "rmul_2025" / "nav2_params.yaml"


def test_global_planner_prefers_wide_clearance_over_shortest_wall_route():
    text = PARAMS.read_text(encoding="utf-8")
    assert 'plugin: "pb_nav2_planners/FootprintSafeGlobalPlanner"' in text
    assert 'delegate: "nav2_smac_planner/SmacPlanner2D"' in text
    assert "endpoint_step: 0.05" in text
    assert "cost_travel_multiplier: 8.0" in text
    assert "inflation_radius: 0.55" in text


def test_global_and_local_inflation_gradients_match():
    text = PARAMS.read_text(encoding="utf-8")
    assert text.count("cost_scaling_factor: 4.0") >= 2
    assert text.count("inflation_radius: 0.55") >= 2
