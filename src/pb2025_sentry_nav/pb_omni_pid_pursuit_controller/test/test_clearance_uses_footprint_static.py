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


def test_clearance_bias_scores_transformed_candidate_poses_with_full_footprint():
    assert "scoreClearanceCandidate(" in SOURCE
    assert "const geometry_msgs::msg::PoseStamped & candidate" in SOURCE
    assert "transformPose(costmap_ros_->getGlobalFrameID(), candidate, costmap_pose)" in SOURCE
    assert "footprintCostAtPose" in SOURCE
    assert "LETHAL_OBSTACLE" in SOURCE
    assert "static_cast<double>(center_cost) >= max_center_cost_" in SOURCE


def test_clearance_bias_does_not_select_a_lethal_side():
    section = SOURCE.split("nav_msgs::msg::Path OmniPidPursuitController::biasGlobalPlanForClearance", 1)[1]
    assert "left_valid = false" in section
    assert "right_valid = false" in section
