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


SOURCE = (Path(__file__).resolve().parents[1] / "src/terrainAnalysisExt.cpp").read_text()


def test_extended_terrain_input_drops_non_finite_points_before_voxelization():
    callback = SOURCE.split("void laserCloudHandler", 1)[1].split(
        "// local terrain cloud", 1
    )[0]
    assert "std::isfinite(pointX)" in callback
    assert "std::isfinite(pointY)" in callback
    assert "std::isfinite(pointZ)" in callback
    assert "std::fabs(pointX) > 100.0f" in callback
    assert "std::fabs(pointY) > 100.0f" in callback
    assert "std::fabs(pointZ) > 100.0f" in callback


def test_extended_terrain_output_drops_non_finite_points_before_publish():
    publish_block = SOURCE.split("// publish points with elevation", 1)[1].split(
        "pubTerrainCloud->publish", 1
    )[0]
    assert "std::isfinite(candidate.x)" in publish_block
    assert "std::isfinite(candidate.y)" in publish_block
    assert "std::isfinite(candidate.z)" in publish_block
    assert "std::fabs(candidate.x) <= 100.0f" in publish_block
    assert "std::fabs(candidate.y) <= 100.0f" in publish_block
    assert "std::fabs(candidate.z) <= 100.0f" in publish_block
