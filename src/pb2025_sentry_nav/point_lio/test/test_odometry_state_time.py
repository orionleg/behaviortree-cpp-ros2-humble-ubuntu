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

SOURCE = (Path(__file__).resolve().parents[1] / "src/laserMapping.cpp").read_text()


def test_odometry_header_is_estimated_state_time_not_processing_time():
    body = SOURCE.split("void publish_odometry(", 1)[1].split("void publish_path", 1)[0]
    assert "odomAftMapped.header.stamp = get_ros_time(time_current);" in body
    assert "odomAftMapped.header.stamp = node->get_clock()->now();" not in body
