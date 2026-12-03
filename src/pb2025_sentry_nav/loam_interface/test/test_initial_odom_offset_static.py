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


SOURCE = (Path(__file__).resolve().parents[1] / "src" / "loam_interface.cpp").read_text(
    encoding="utf-8"
)


def test_initial_odom_to_base_is_composed_with_base_to_lidar_extrinsic():
    assert (
        "lookupTransform(\n        odom_frame_, base_frame_, msg->header.stamp"
        in SOURCE
    )
    assert "tf_odom_to_base" in SOURCE
    assert (
        "tf_odom_to_lidar_odom_ = tf_odom_to_base * tf_base_frame_to_lidar"
        in " ".join(SOURCE.split())
    )


def test_registered_cloud_uses_the_initial_odom_alignment():
    assert "tf_odom_to_lidar_odom_" in SOURCE
    assert (
        "transformPointCloud(odom_frame_, tf_odom_to_lidar_odom_, *msg, *out)" in SOURCE
    )


def test_point_cloud_callback_waits_for_initial_alignment():
    callback = SOURCE.split("void LoamInterfaceNode::pointCloudCallback", 1)[1].split(
        "void LoamInterfaceNode::odometryCallback", 1
    )[0]
    assert "if (!base_frame_to_lidar_initialized_)" in callback
    assert "return;" in callback
