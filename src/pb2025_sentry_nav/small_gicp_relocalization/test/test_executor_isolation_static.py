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
MAIN = PACKAGE / "app" / "small_gicp_relocalization_mt_main.cpp"
CMAKE = PACKAGE / "CMakeLists.txt"
LOCALIZATION_LAUNCH = (
    PACKAGE.parent / "pb2025_nav_bringup" / "launch" / "localization_launch.py"
)
STANDALONE_LAUNCH = PACKAGE / "launch" / "small_gicp_relocalization_launch.py"


def test_small_gicp_has_dedicated_multithreaded_executor():
    source = MAIN.read_text(encoding="utf-8")
    assert "rclcpp::executors::MultiThreadedExecutor" in source
    assert "executor.add_node(node)" in source
    assert "executor.spin()" in source


def test_cmake_builds_dedicated_multithreaded_executable():
    source = CMAKE.read_text(encoding="utf-8")
    assert "${PROJECT_NAME}_mt_node" in source
    assert "app/small_gicp_relocalization_mt_main.cpp" in source


def test_localization_launch_keeps_gicp_out_of_component_container():
    source = LOCALIZATION_LAUNCH.read_text(encoding="utf-8")
    assert 'executable="small_gicp_relocalization_mt_node"' in source
    assert (
        'plugin="small_gicp_relocalization::SmallGicpRelocalizationNode"' not in source
    )
    assert "start_small_gicp_node" in source


def test_standalone_launch_uses_multithreaded_executor():
    source = STANDALONE_LAUNCH.read_text(encoding="utf-8")
    assert 'executable="small_gicp_relocalization_mt_node"' in source
