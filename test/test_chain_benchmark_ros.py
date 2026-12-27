# Copyright 2026 Thornbots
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
"""chain_benchmark reports drops and delays injected into the real CV nodes."""

from pathlib import Path
import re
import subprocess

from ament_index_python.packages import get_package_prefix
import pytest

SELECTOR = 'target_selector /cv/panel_detections'
TRACKED = 'header stamp -> /cv/tracker/target_state'


def bench(*args):
    """Run the harness and return its table as {row name: cells}."""
    exe = Path(get_package_prefix('thornbots_pkg')) / 'lib/thornbots_pkg/chain_benchmark'
    done = subprocess.run([str(exe), *map(str, args)], capture_output=True, text=True, timeout=90)
    assert done.returncode == 0, done.stdout + done.stderr
    print(done.stdout)
    rows = [[c.strip() for c in line.strip('|').split('|')]
            for line in done.stdout.splitlines() if line.startswith('|')]
    return {row[0]: row[1:] for row in rows}


def drops(row):
    """Return (dropped, published)."""
    return tuple(map(int, re.match(r'(\d+)/(\d+) ', row[5]).groups()))


def eventually(check, attempts=3):
    """Rerun a timing check: a stalled host drops and delays frames for real."""
    for attempt in range(attempts):
        try:
            return check()
        except AssertionError:
            if attempt == attempts - 1:
                raise


@pytest.fixture(scope='module')
def bag(tmp_path_factory):
    """4 s of synthetic input as a rosbag."""
    path = tmp_path_factory.mktemp('chain') / 'bag'
    bench('--synthetic', 4, '--save-bag', path)
    return path


def test_known_drop(bag):
    def check():
        table = bench('--bag', bag, '--drop-every', 10)
        assert table[SELECTOR][0] == '216'
        assert drops(table[SELECTOR]) == (24, 240)
        assert drops(table[TRACKED]) == (24, 240)
    eventually(check)


def test_known_delay(bag):
    def check():
        clean, slow = bench('--bag', bag), bench('--bag', bag, '--delay-ms', 8)
        assert drops(clean[SELECTOR]) == (0, 240)
        assert drops(clean[TRACKED]) == (0, 240)
        for name in (SELECTOR, TRACKED):  # p50: a loaded host stretches the tail
            added = float(slow[name][1]) - float(clean[name][1])
            assert 7.0 < added < 14.0, name
    eventually(check)


def test_overload_drops():
    # 40 ms per frame serves 25 of 60 Hz; the queue of 10 absorbs a little.
    def check():
        dropped, published = drops(bench('--synthetic', 5, '--delay-ms', 40)[SELECTOR])
        assert published == 300
        assert 0.45 < dropped / published < 0.75
    eventually(check)


def test_usage_error():
    exe = Path(get_package_prefix('thornbots_pkg')) / 'lib/thornbots_pkg/chain_benchmark'
    done = subprocess.run([str(exe)], capture_output=True, text=True, timeout=30)
    assert done.returncode == 2
    assert 'usage' in done.stderr
