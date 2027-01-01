# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.
from pathlib import Path
import re
import subprocess

from ament_index_python.packages import get_package_prefix
import pytest

SELECTOR = 'target_selector /cv/panel_detections'
TRACKED = 'header stamp -> /cv/tracker/target_state'


def bench(*args):
    exe = Path(get_package_prefix('thornbots_pkg')) / 'lib/thornbots_pkg/chain_benchmark'
    done = subprocess.run([str(exe), *map(str, args)], capture_output=True, text=True, timeout=90)
    assert done.returncode == 0, done.stdout + done.stderr
    print(done.stdout)
    rows = [[c.strip() for c in line.strip('|').split('|')]
            for line in done.stdout.splitlines() if line.startswith('|')]
    return {row[0]: row[1:] for row in rows}


def drops(row):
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
