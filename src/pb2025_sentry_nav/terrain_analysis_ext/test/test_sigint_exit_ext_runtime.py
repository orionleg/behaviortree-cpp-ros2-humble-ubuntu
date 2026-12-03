# Copyright 2026 team_sentry contributors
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

"""Actual process must leave a no-input spin loop cleanly on SIGINT."""
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import pytest


@pytest.mark.parametrize("iteration", range(3))
def test_sigint_does_not_construct_an_executor_after_context_shutdown(iteration):
    executable = Path(
        os.environ.get(
            "TERRAIN_TEST_EXECUTABLE",
            str(
                Path(get_package_prefix("terrain_analysis_ext"))
                / "lib/terrain_analysis_ext/terrainAnalysisExt"
            ),
        )
    )
    process = subprocess.Popen(
        [str(executable)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        time.sleep(0.6)
        assert process.poll() is None, "node exited before the signal regression"
        process.send_signal(signal.SIGINT)
        output, _ = process.communicate(timeout=4)
        assert process.returncode == 0, output
        assert "failed to create guard condition" not in output
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
            process.communicate(timeout=3)
