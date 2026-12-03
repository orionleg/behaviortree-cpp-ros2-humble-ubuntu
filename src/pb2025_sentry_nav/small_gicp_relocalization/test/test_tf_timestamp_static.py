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
    Path(__file__).resolve().parents[1] / "src" / "small_gicp_relocalization.cpp"
).read_text()
HEADER = (
    Path(__file__).resolve().parents[1]
    / "include"
    / "small_gicp_relocalization"
    / "small_gicp_relocalization.hpp"
).read_text()


def test_map_to_odom_tf_uses_current_ros_time_without_future_dating():
    start = SOURCE.index("void SmallGicpRelocalizationNode::publishTransform()")
    end = SOURCE.index("void SmallGicpRelocalizationNode::initialPoseCallback", start)
    publish_transform = SOURCE[start:end]

    assert "transform_tolerance_sec" in SOURCE
    assert "transform_tolerance_sec_" in HEADER
    assert "transform_stamped.header.stamp = this->now();" in publish_transform
    assert (
        "this->now() + rclcpp::Duration::from_seconds(transform_tolerance_sec_)"
        not in publish_transform
    )
    assert "last_scan_time_ + rclcpp::Duration" not in publish_transform


def test_registration_does_not_block_transform_timer():
    assert "registration_callback_group_" in HEADER
    assert "transform_callback_group_" in HEADER
    assert "cloud_mutex_" in HEADER
    assert "result_mutex_" in HEADER
    assert "registration_callback_group_ =" in SOURCE
    assert "transform_callback_group_ =" in SOURCE
    assert SOURCE.count("this->create_callback_group") >= 2
    assert "registration_callback_group_);" in SOURCE
    assert "transform_callback_group_);" in SOURCE


def test_prior_map_uses_explicit_camera_init_contract():
    start = SOURCE.index("void SmallGicpRelocalizationNode::loadGlobalMap")
    end = SOURCE.index("void SmallGicpRelocalizationNode::registeredPcdCallback", start)
    load_map = SOURCE[start:end]
    assert (
        "RMUL prior and Point-LIO cloud_registered are both in camera_init" in load_map
    )
    assert "initial_map_to_odom_" in SOURCE
    assert "lookupTransform" not in load_map


def test_planar_output_projects_gicp_pose_to_se2():
    assert 'declare_parameter("planar_output", false)' in SOURCE
    assert "planar_output_" in SOURCE
    assert "AngleAxisd(yaw, Eigen::Vector3d::UnitZ())" in SOURCE


def test_gicp_failure_log_contains_registration_boundary_diagnostics():
    assert "GICP did not converge: target=" in SOURCE
    assert "current_scan_frame_id_.c_str()" in SOURCE
    assert "GICP result: converged=" in SOURCE
