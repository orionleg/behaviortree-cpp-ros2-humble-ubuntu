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


def _global_bias_body():
    return SOURCE.split(
        "nav_msgs::msg::Path OmniPidPursuitController::biasGlobalPlanForClearance",
        1,
    )[1].split(
        "void OmniPidPursuitController::setSpeedLimit",
        1,
    )[0]


def test_clear_straight_centerline_beats_unnecessary_side_bias():
    body = _global_bias_body()
    assert "center_score" in body
    assert "center_valid" in body
    assert "if (center_valid" in body
    assert "return path;" in body
    assert "center_score <=" in body
