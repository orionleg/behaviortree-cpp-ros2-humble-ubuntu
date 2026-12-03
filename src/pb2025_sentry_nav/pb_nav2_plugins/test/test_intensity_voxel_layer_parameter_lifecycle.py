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
    / "layers"
    / "intensity_voxel_layer.cpp"
)


def test_intensity_voxel_parameters_are_idempotent_across_reconfigure():
    source = SOURCE.read_text(encoding="utf-8")
    assert "has_parameter(parameter_name)" in source
    assert "get_parameter(parameter_name)" in source
    assert "declare_parameter(name_ + \".z_voxels\", 16)" not in source
    assert "declare_parameter(name_ + \".origin_z\", 16.0)" not in source
