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

PACKAGE = Path(__file__).resolve().parents[1]


def test_point_lio_default_topics_are_valid_relative_ros_names():
    source = (PACKAGE / "src" / "parameters.cpp").read_text(encoding="utf-8")
    assert '"common.lid_topic", "livox/lidar"' in source
    assert '"common.imu_topic", "livox/imu"' in source
    assert '"common.lid_topic", ".livox.lidar"' not in source
    assert '"common.imu_topic", ".livox.imu"' not in source


def test_velodyne_preprocess_rejects_nonfinite_xyz():
    source = (PACKAGE / "src" / "preprocess.cpp").read_text(encoding="utf-8")
    assert "!std::isfinite(added_pt.x)" in source
    assert "!std::isfinite(added_pt.y)" in source
    assert "!std::isfinite(added_pt.z)" in source
