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

"""Compile/run the captured-map acceptance regression without changing CTest or install.

Run after sourcing native_host/setup_original.bash. Reuse the original-runtime
compiler/link arguments already verified in planner_fix_ws. A nonzero result
means navigation is still broken; expected collision rejection is not a pass.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=Path(__file__).resolve().parents[4])
    parser.add_argument('--snapshot', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    ws = args.workspace.resolve()
    snapshot = args.snapshot or Path(__file__).with_name('fixtures') / 'real_2027_costmap_snapshot.json'
    output = args.output or ws / 'native_host/evidence/fixes_20261105/planner/real_costmap_replay'
    output.mkdir(parents=True, exist_ok=True)
    build = ws / 'native_host/planner_fix_ws/build/pb_nav2_plugins'
    commands = json.loads((build / 'compile_commands.json').read_text())
    compile_cmd = next(c for c in commands if c['file'].endswith('/test_footprint_safe_global_planner.cpp'))
    source = Path(__file__).with_name('real_costmap_regression.cpp').resolve()
    obj = output / 'real_costmap_regression.o'
    binary = output / 'real_costmap_regression'
    command = shlex.split(compile_cmd['command'])
    command[command.index('-o') + 1] = str(obj)
    command[command.index('-c') + 1] = str(source)
    subprocess.run(command, cwd=build, check=True)
    link = shlex.split((build / 'CMakeFiles/test_footprint_safe_global_planner.dir/link.txt').read_text())
    link[1] = str(obj)
    link[link.index('-o') + 1] = str(binary)
    subprocess.run(link, cwd=build, check=True)
    env = dict(os.environ, PB_COSTMAP_SNAPSHOT=str(snapshot), ROS_LOG_DIR=str(output / 'ros'))
    result = subprocess.run([str(binary)], cwd=build, env=env, text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    (output / 'acceptance.log').write_text(result.stdout)
    reports = [json.loads(line.split('REAL_COSTMAP_REPORT ', 1)[1])
               for line in result.stdout.splitlines() if line.startswith('REAL_COSTMAP_REPORT ')]
    manifest = {'snapshot': str(snapshot), 'snapshot_sha256': hashlib.sha256(snapshot.read_bytes()).hexdigest(),
                'binary': str(binary), 'returncode': result.returncode, 'reports': reports}
    (output / 'report.json').write_text(json.dumps(manifest, indent=2) + '\n')
    for report in reports:
        print(json.dumps({k: v for k, v in report.items() if k not in {'path', 'failed_segments', 'unsmoothed_diagnostic_only', 'runtime_library_mappings'}}, indent=2))
        print('failed_segments:', len(report['failed_segments']))
        print('first_failures:', json.dumps(report['failed_segments'][:2], indent=2))
    print('gtest status:', result.returncode, 'full evidence:', output)
    for line in result.stdout.splitlines():
        if any(s in line for s in ('[  PASSED  ]', '[  FAILED  ]', 'Actual:', 'Expected:')):
            print(line)
    return result.returncode


if __name__ == '__main__':
    sys.exit(main())
