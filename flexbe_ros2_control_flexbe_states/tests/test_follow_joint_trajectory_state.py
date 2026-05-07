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

"""Unit tests for tolerance coercion and trajectory validation in trajectory following states."""

import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

_PACKAGE_ROOT = Path(__file__).resolve().parent.parent
if str(_PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(_PACKAGE_ROOT))

from action_msgs.msg import GoalStatus  # noqa: E402

from control_msgs.action import FollowJointTrajectory  # noqa: E402
from control_msgs.msg import JointTolerance  # noqa: E402

from flexbe_ros2_control_flexbe_states.follow_joint_trajectory_multi_dof_state import (  # noqa: E402
    FollowJointTrajectoryMultiDofState,
)
from flexbe_ros2_control_flexbe_states.follow_joint_trajectory_state import (  # noqa: E402
    FollowJointTrajectoryState,
)

from moveit_msgs.msg import RobotTrajectory  # noqa: E402

from rclpy.duration import Duration  # noqa: E402

from trajectory_msgs.msg import JointTrajectory  # noqa: E402

_FJS = 'flexbe_ros2_control_flexbe_states.follow_joint_trajectory_state'
_FJMS = 'flexbe_ros2_control_flexbe_states.follow_joint_trajectory_multi_dof_state'


class _FakeUserdata(SimpleNamespace):

    def __contains__(self, key):
        return hasattr(self, key)

    def __getitem__(self, key):
        return getattr(self, key)


def _make_fjs():
    """Return a FollowJointTrajectoryState with __init__ bypassed."""
    state = object.__new__(FollowJointTrajectoryState)
    state._error = False
    state._return = None
    state._error_string = None
    state._name = 'FollowJointTrajectoryState'
    state._topic = '/joint_trajectory_controller/follow_joint_trajectory'
    return state


def _make_fjms():
    """Return a FollowJointTrajectoryMultiDofState with __init__ bypassed."""
    state = object.__new__(FollowJointTrajectoryMultiDofState)
    state._error = False
    state._return = None
    state._error_string = None
    state._name = 'FollowJointTrajectoryMultiDofState'
    state._topic = '/joint_trajectory_controller/follow_joint_trajectory'
    return state


class _FakeTime:
    """Minimal stand-in for rclpy.time.Time that supports subtraction to Duration without C-ext init."""

    def __init__(self, ns):
        self._ns = ns

    @property
    def nanoseconds(self):
        return self._ns

    def __sub__(self, other):
        return Duration(nanoseconds=self._ns - other._ns)


def _make_fjs_executing():
    """Return an FJS in the execution loop: goal sent, no result yet, timeout imminent."""
    state = _make_fjs()
    state._verbose = False
    state._timeout = Duration(nanoseconds=int(1e9))    # 1-second timeout budget
    state._start_time = SimpleNamespace(nanoseconds=0)  # goal sent at t=0

    class _FakeClient:

        def has_feedback(self, topic):
            return False

        def has_result(self, topic):
            return False

        def get_state(self, topic):
            return GoalStatus.STATUS_EXECUTING

    state._client = _FakeClient()
    # Clock reports 5 seconds elapsed — well past the 1-second timeout.
    state._node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(5e9)))
    )
    return state


# ── _coerce_joint_tolerances (FollowJointTrajectoryState) ─────────────────────

@patch(f'{_FJS}.Logger.logerr')
def test_coerce_tolerances_deep_copies_joint_tolerance_list(_logerr):
    """A list of JointTolerance objects is returned as a distinct deep copy."""
    tols = [JointTolerance(name='j1', position=0.01), JointTolerance(name='j2', position=0.02)]
    state = _make_fjs()
    result = state._coerce_joint_tolerances(_FakeUserdata(joint_goal_tolerances=tols), 'joint_goal_tolerances')
    assert result is not tols
    assert len(result) == 2
    assert all(isinstance(t, JointTolerance) for t in result)
    assert not state._error


@patch(f'{_FJS}.Logger.logerr')
def test_coerce_tolerances_converts_numeric_list_to_joint_tolerances(_logerr):
    """A list of floats is converted element-wise to JointTolerance position values."""
    state = _make_fjs()
    result = state._coerce_joint_tolerances(
        _FakeUserdata(joint_goal_tolerances=[0.01, 0.02, 0.03]), 'joint_goal_tolerances'
    )
    assert len(result) == 3
    assert all(isinstance(t, JointTolerance) for t in result)
    assert abs(result[0].position - 0.01) < 1e-9
    assert abs(result[2].position - 0.03) < 1e-9
    assert not state._error


@patch(f'{_FJS}.Logger.logerr')
def test_coerce_tolerances_returns_empty_list_unchanged(_logerr):
    """An empty tolerance list is returned as-is without error."""
    state = _make_fjs()
    result = state._coerce_joint_tolerances(_FakeUserdata(joint_goal_tolerances=[]), 'joint_goal_tolerances')
    assert result == []
    assert not state._error


@patch(f'{_FJS}.Logger.logerr')
def test_coerce_tolerances_missing_key_sets_error_and_returns_none(_logerr):
    """A missing userdata key sets the error flag, logs, and returns None."""
    state = _make_fjs()
    result = state._coerce_joint_tolerances(_FakeUserdata(), 'joint_goal_tolerances')
    assert result is None
    assert state._error
    _logerr.assert_called_once()


@patch(f'{_FJS}.Logger.logerr')
def test_coerce_tolerances_non_numeric_value_sets_error(_logerr):
    """A list containing a non-numeric, non-JointTolerance value sets the error flag."""
    state = _make_fjs()
    result = state._coerce_joint_tolerances(
        _FakeUserdata(joint_goal_tolerances=['not-a-number']), 'joint_goal_tolerances'
    )
    assert result is None
    assert state._error


# ── _coerce_joint_trajectory (FollowJointTrajectoryState) ─────────────────────

@patch(f'{_FJS}.Logger.logerr')
def test_coerce_trajectory_deep_copies_joint_trajectory(_logerr):
    """A JointTrajectory input is returned as a distinct deep copy."""
    traj = JointTrajectory()
    traj.joint_names = ['j1', 'j2']
    state = _make_fjs()
    result = state._coerce_joint_trajectory(_FakeUserdata(joint_trajectory=traj))
    assert isinstance(result, JointTrajectory)
    assert result is not traj
    assert list(result.joint_names) == ['j1', 'j2']
    assert not state._error


@patch(f'{_FJS}.Logger.logerr')
def test_coerce_trajectory_extracts_joint_trajectory_from_robot_trajectory(_logerr):
    """A RobotTrajectory input yields the embedded JointTrajectory."""
    rt = RobotTrajectory()
    rt.joint_trajectory.joint_names = ['shoulder', 'elbow']
    state = _make_fjs()
    result = state._coerce_joint_trajectory(_FakeUserdata(joint_trajectory=rt))
    assert isinstance(result, JointTrajectory)
    assert list(result.joint_names) == ['shoulder', 'elbow']
    assert not state._error


@patch(f'{_FJS}.Logger.logerr')
def test_coerce_trajectory_missing_key_sets_error(_logerr):
    """A missing joint_trajectory key sets the error flag and returns None."""
    state = _make_fjs()
    result = state._coerce_joint_trajectory(_FakeUserdata())
    assert result is None
    assert state._error
    _logerr.assert_called_once()


@patch(f'{_FJS}.Logger.logerr')
def test_coerce_trajectory_wrong_type_sets_error(_logerr):
    """A joint_trajectory value of an unexpected type sets the error flag."""
    state = _make_fjs()
    result = state._coerce_joint_trajectory(_FakeUserdata(joint_trajectory='not-a-trajectory'))
    assert result is None
    assert state._error


# ── _validate_tolerance_lengths ────────────────────────────────────────────────

@patch(f'{_FJS}.Logger.logerr')
def test_validate_tolerance_lengths_matching_returns_true(_logerr):
    """Equal joint, path, and goal counts return True with no error."""
    state = _make_fjs()
    assert state._validate_tolerance_lengths(3, 3, 3) is True
    assert not state._error
    _logerr.assert_not_called()


@patch(f'{_FJS}.Logger.logerr')
def test_validate_tolerance_lengths_path_mismatch_sets_error(_logerr):
    """A path-tolerance count that differs from joint count sets the error flag."""
    state = _make_fjs()
    assert state._validate_tolerance_lengths(3, 2, 3) is False
    assert state._error


@patch(f'{_FJS}.Logger.logerr')
def test_validate_tolerance_lengths_goal_mismatch_sets_error(_logerr):
    """A goal-tolerance count that differs from joint count sets the error flag."""
    state = _make_fjs()
    assert state._validate_tolerance_lengths(3, 3, 2) is False
    assert state._error


# ── FollowJointTrajectoryMultiDofState: tolerance coercion contrast ────────────

@patch(f'{_FJMS}.Logger.logerr')
def test_multi_dof_accepts_numeric_tolerance_list(_logerr):
    """Multi-DOF variant converts a list of floats to JointTolerance position values."""
    state = _make_fjms()
    result = state._coerce_joint_tolerances(
        _FakeUserdata(joint_goal_tolerances=[0.01, 0.02]), 'joint_goal_tolerances'
    )
    assert len(result) == 2
    assert all(isinstance(t, JointTolerance) for t in result)
    assert abs(result[0].position - 0.01) < 1e-9
    assert not state._error
    _logerr.assert_not_called()


@patch(f'{_FJMS}.Logger.logerr')
def test_multi_dof_accepts_joint_tolerance_list(_logerr):
    """Multi-DOF variant accepts a list of JointTolerance objects and deep-copies it."""
    tols = [JointTolerance(name='j1', position=0.01)]
    state = _make_fjms()
    result = state._coerce_joint_tolerances(
        _FakeUserdata(joint_goal_tolerances=tols), 'joint_goal_tolerances'
    )
    assert result is not tols
    assert len(result) == 1
    assert not state._error


# ── execute(): short-circuit paths ────────────────────────────────────────────

def test_execute_returns_failed_immediately_when_error_flag_set():
    """execute() short-circuits to 'failed' without touching the client when _error is set."""
    state = _make_fjs()
    state._error = True
    result = state.execute(_FakeUserdata())
    assert result == 'failed'


def test_execute_returns_cached_outcome_and_sets_error_string():
    """execute() returns the cached _return value and writes _error_string into userdata."""
    state = _make_fjs()
    state._return = 'successful'
    state._error_string = 'reached goal'
    ud = _FakeUserdata()
    result = state.execute(ud)
    assert result == 'successful'
    assert ud.error_string == 'reached goal'


# ── execute(): timeout ────────────────────────────────────────────────────

def test_execute_returns_timeout_when_deadline_exceeded():
    """execute() returns 'timeout' and caches the outcome when the action timeout expires."""
    state = _make_fjs_executing()
    result = state.execute(_FakeUserdata())
    assert result == 'timeout'
    assert state._return == 'timeout'
    assert state._error_string is not None


# ── on_enter(): trajectory age rejection (max_delay) ─────────────────────────

@patch(f'{_FJS}.Time')
@patch(f'{_FJS}.Logger.logerr')
def test_on_enter_rejects_stale_trajectory_sets_failed(_logerr, _mock_time):
    """on_enter() sets _error=True and _return='failed' when trajectory age exceeds max_delay."""
    state = _make_fjs()
    state._max_delay = Duration(nanoseconds=int(1e9))   # 1-second limit
    state._action_goal = FollowJointTrajectory.Goal()
    state._timeout_sec = 0.5

    # Clock reports 10 seconds past epoch — far beyond the 1-second max_delay.
    fake_now = _FakeTime(int(10e9))
    state._node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: fake_now)
    )
    # Time.from_msg() returns epoch (t=0), so elapsed = 10 s >> 1 s limit.
    _mock_time.from_msg.return_value = _FakeTime(0)

    ud = _FakeUserdata(
        joint_trajectory=JointTrajectory(),
        joint_goal_tolerances=[],
        joint_path_tolerances=[],
    )
    state.on_enter(ud)

    assert state._error is True
    assert state._return == 'failed'
    _logerr.assert_called_once()
