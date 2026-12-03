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
    Path(__file__).resolve().parents[1] / "src" / "small_gicp_relocalization.cpp"
).read_text(encoding="utf-8")


def test_registration_debug_log_uses_supported_result_fields():
    assert "result.error" in SOURCE
    assert "result.iterations" not in SOURCE
    assert "GICP result: converged=" in SOURCE
    assert "register_->optimizer.max_iterations = 30;" in SOURCE
    assert "register_->optimizer.verbose = false;" in SOURCE
    assert "Rejecting implausible GICP correction" in SOURCE
    assert "translation_jump > 1.0" in SOURCE
