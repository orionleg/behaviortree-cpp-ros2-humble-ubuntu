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


def test_extended_terrain_map_output_preserves_registered_scan_stamp():
    callback = SOURCE.split("void laserCloudHandler", 1)[1].split(
        "// local terrain cloud", 1
    )[0]
    publish_block = SOURCE.split("// publish points with elevation", 1)[1].split(
        "pubTerrainCloud->publish", 1
    )[0]
    assert "laserCloudStamp = laserCloud2->header.stamp" in callback
    assert "terrainCloud2.header.stamp = laserCloudStamp" in publish_block
    assert "nh->now()" not in publish_block
