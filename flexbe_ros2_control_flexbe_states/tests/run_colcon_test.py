# Copyright 2026 Capable Humanitarian Robotics and Intelligent Systems Lab (CHRISLab),
# Christopher Newport University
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

"""Colcon tests for flexbe_ros2_control_flexbe_states."""

import os
import sys
import tempfile
from pathlib import Path

from flexbe_testing.py_tester import PyTester

from test_generation import generate_import_only_tests


PACKAGE_NAME = 'flexbe_ros2_control_flexbe_states'
PACKAGE_DIR = Path(__file__).resolve().parent.parent / PACKAGE_NAME
PACKAGE_ROOT = PACKAGE_DIR.parent

if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))


def _create_generated_tests_dir():
    """Create a writable directory for generated test descriptors."""
    ros_log_dir = os.environ.get('ROS_LOG_DIR')
    if ros_log_dir:
        base_dir = Path(ros_log_dir).resolve().parent
        base_dir.mkdir(parents=True, exist_ok=True)
        return Path(tempfile.mkdtemp(prefix=f'{PACKAGE_NAME}_tests_', dir=base_dir))
    return Path(tempfile.mkdtemp(prefix=f'{PACKAGE_NAME}_tests_'))


GENERATED_TEST_DIR = _create_generated_tests_dir()
os.environ.setdefault('ROS_LOG_DIR', str(GENERATED_TEST_DIR / 'ros_log'))
Path(os.environ['ROS_LOG_DIR']).mkdir(parents=True, exist_ok=True)
GENERATED_TEST_NAMES = generate_import_only_tests(PACKAGE_DIR, GENERATED_TEST_DIR)


class TestFlexBEROS2ControlStates(PyTester):
    """Run FlexBE state test descriptors through pytest."""

    @classmethod
    def setUpClass(cls):
        """Configure the package under test."""
        PyTester._package = PACKAGE_NAME
        PyTester._tests_folder = None
        PyTester._file_path = str(GENERATED_TEST_DIR)


def _make_test(test_name):
    def test(self):
        self.run_test(test_name)

    test.__name__ = f'test_{test_name}'
    test.__doc__ = f"Run FlexBE unit test '{test_name}'."
    return test


for _test_name in GENERATED_TEST_NAMES:
    setattr(TestFlexBEROS2ControlStates, f'test_{_test_name}', _make_test(_test_name))


TESTS_DIR = Path(__file__).resolve().parent

_FUNCTIONAL_TEST_TIMEOUTS = {
    'load_controller_state_unavailable': {'timeout_sec': 2.0, 'max_cnt': 5000},
    'query_controller_state_missing_name': {'timeout_sec': 2.0, 'max_cnt': 500},
}


class TestFlexBEROS2ControlFunctional(PyTester):
    """Run handwritten FlexBE functional test descriptors through pytest."""

    @classmethod
    def setUpClass(cls):
        """Point PyTester at the source tests directory for functional .test files."""
        PyTester._package = PACKAGE_NAME
        PyTester._tests_folder = None
        PyTester._file_path = str(TESTS_DIR)


def _make_functional_test(test_name):
    def test(self):
        self.run_test(test_name, **_FUNCTIONAL_TEST_TIMEOUTS.get(test_name, {}))

    test.__name__ = f'test_{test_name}'
    test.__doc__ = f"Run FlexBE functional test '{test_name}'."
    return test


for _test_name in _FUNCTIONAL_TEST_TIMEOUTS:
    setattr(TestFlexBEROS2ControlFunctional, f'test_{_test_name}', _make_functional_test(_test_name))
