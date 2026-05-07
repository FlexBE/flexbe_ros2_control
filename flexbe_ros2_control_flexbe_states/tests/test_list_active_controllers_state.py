#!/usr/bin/env python3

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

"""Unit tests for controller filtering logic in ListActiveControllersState.execute()."""

import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

_PACKAGE_ROOT = Path(__file__).resolve().parent.parent
if str(_PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_ROOT))

from flexbe_ros2_control_flexbe_states.list_active_controllers_state import (  # noqa: E402
    ListActiveControllersState,
)

_MODULE = 'flexbe_ros2_control_flexbe_states.list_active_controllers_state'
_SVC = '/controller_manager/list_controllers'


class _FakeUserdata(SimpleNamespace):

    def __contains__(self, key):
        return hasattr(self, key)

    def __setitem__(self, key, value):
        setattr(self, key, value)


def _make_state(controller_specs):
    """Return a pre-loaded ListActiveControllersState; controller_specs is [(name, state_str), ...]."""
    controllers = [SimpleNamespace(name=n, state=s) for n, s in controller_specs]
    srv_result = SimpleNamespace(controller=controllers)

    class _FakeSvc:

        def done(self, _topic):
            return True

        def result(self, _topic):
            return srv_result

    state = object.__new__(ListActiveControllersState)
    state._return = None
    state._service_called = True
    state._full_service_name = _SVC
    state._service = _FakeSvc()
    # Set timing attributes so the timeout branch is unreachable (elapsed == 0, timeout >> 0).
    _ts = SimpleNamespace(nanoseconds=0)
    state._start_time = _ts
    state._timeout_duration = SimpleNamespace(nanoseconds=int(10e9))
    state._node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: _ts))
    return state


@patch(f'{_MODULE}.Logger.loginfo')
def test_filtering_returns_only_active_controllers(_loginfo):
    """Controllers with state 'active' are returned; all others are excluded."""
    state = _make_state([('ctrl_a', 'active'), ('ctrl_b', 'inactive'), ('ctrl_c', 'active')])
    ud = _FakeUserdata()
    assert state.execute(ud) == 'done'
    assert set(ud.controllers) == {'ctrl_a', 'ctrl_c'}


@patch(f'{_MODULE}.Logger.loginfo')
def test_filtering_is_case_insensitive(_loginfo):
    """State strings 'Active' and 'ACTIVE' are treated the same as 'active'."""
    state = _make_state([('ctrl_a', 'Active'), ('ctrl_b', 'ACTIVE'), ('ctrl_c', 'inactive')])
    ud = _FakeUserdata()
    assert state.execute(ud) == 'done'
    assert set(ud.controllers) == {'ctrl_a', 'ctrl_b'}


@patch(f'{_MODULE}.Logger.loginfo')
def test_all_inactive_controllers_returns_empty_list(_loginfo):
    """When no controllers are active the output list is empty."""
    state = _make_state([('ctrl_a', 'inactive'), ('ctrl_b', 'finalized')])
    ud = _FakeUserdata()
    assert state.execute(ud) == 'done'
    assert ud.controllers == []


@patch(f'{_MODULE}.Logger.loginfo')
def test_empty_controller_list_returns_empty(_loginfo):
    """A response with zero controllers produces an empty output list."""
    state = _make_state([])
    ud = _FakeUserdata()
    assert state.execute(ud) == 'done'
    assert ud.controllers == []


@patch(f'{_MODULE}.Logger.loginfo')
def test_cached_outcome_skips_service_result_processing(_loginfo):
    """A second execute() call returns the cached outcome without re-querying the service."""
    state = _make_state([('ctrl', 'active')])
    state._return = 'done'  # already cached from a prior cycle
    ud = _FakeUserdata()
    assert state.execute(ud) == 'done'
    _loginfo.assert_not_called()
