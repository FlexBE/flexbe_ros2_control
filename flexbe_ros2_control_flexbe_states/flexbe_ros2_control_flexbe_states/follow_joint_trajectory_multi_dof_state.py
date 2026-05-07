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

"""Follow multi-DOF joint trajectory FlexBE state."""

import copy

from action_msgs.msg import GoalStatus

from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyActionClient

from moveit_msgs.msg import RobotTrajectory

from rclpy.duration import Duration
from rclpy.time import Time

from trajectory_msgs.msg import MultiDOFJointTrajectory


class FollowJointTrajectoryMultiDofState(EventState):
    """
    State used to execute a `MultiDOFJointTrajectory`.

    -- verbose                 bool                    Log action feedback while the goal is running.
                                                      (default: False)
    -- goal_time_tolerance     double                  Extra time allowed after the nominal trajectory end.
    -- timeout                 double                  How long to wait on the action response.
                                                      (default: 5.0 seconds)
    -- max_delay               double                  Maximum allowed trajectory age before sending.
                                                      (default: -1.0 to ignore age)
    -- wait_duration           double                  How long to wait for the action server.
                                                      Use 0.0 to wait indefinitely.
    -- action_name             string                  Action name for the FollowJointTrajectory action.
                                                      (default: '/follow_joint_trajectory')
    -- controller_name         string                  Name of the controller namespace.
                                                      (default: '/joint_trajectory_controller')

    ># joint_trajectory        MultiDOFJointTrajectory  Multi-DOF trajectory to execute.
    ># joint_goal_tolerances   JointTolerance[]        Goal tolerances for each joint; a list of floats
                                                      is also accepted and converted to position values.
    ># joint_path_tolerances   JointTolerance[]        Path tolerances for each joint; a list of floats
                                                      is also accepted and converted to position values.

    #> error_string            string                  Status message explaining any errors.

    <= done                                      Trajectory executed successfully.
    <= invalid_goal                                    Provided goal was invalid.
    <= invalid_joints                                  Provided trajectory contains invalid joints.
    <= old_header_timestamp                            Trajectory header timestamp was too old.
    <= path_tolerance_violated                         Controller reported a path tolerance violation.
    <= goal_tolerance_violated                         Controller reported a goal tolerance violation.
    <= failed                                          Trajectory failed for another reason.
    <= timeout                                    Action result did not return in time.
    """

    def __init__(
        self,
        verbose=False,
        goal_time_tolerance=10.0,
        timeout=5.0,
        max_delay=-1.0,
        wait_duration=5.0,
        action_name='/follow_joint_trajectory',
        controller_name='/joint_trajectory_controller',
    ):
        """Initialize the state and cache the action configuration."""
        super().__init__(
            input_keys=['joint_trajectory', 'joint_goal_tolerances', 'joint_path_tolerances'],
            output_keys=['error_string'],
            outcomes=[
                'done',
                'invalid_goal',
                'invalid_joints',
                'old_header_timestamp',
                'path_tolerance_violated',
                'goal_tolerance_violated',
                'failed',
                'timeout',
            ],
        )

        self._timeout = Duration(seconds=timeout)
        self._timeout_sec = wait_duration
        self._topic = f'{controller_name}{action_name}'
        self._max_delay = Duration(seconds=max_delay) if max_delay > 0 else None
        self._verbose = verbose

        self._client = None
        self._error = False
        self._start_time = None
        self._return = None
        self._error_string = None

        self._action_goal = FollowJointTrajectory.Goal()
        self._action_goal.goal_time_tolerance = Duration(seconds=goal_time_tolerance).to_msg()

        ProxyActionClient.initialize(FollowJointTrajectoryMultiDofState._node)

    def on_start(self):
        """Create the shared action client when the behavior starts."""
        self._client = ProxyActionClient({self._topic: FollowJointTrajectory}, wait_duration=0.0)

    def on_stop(self):
        """Remove the shared action client when the behavior stops."""
        ProxyActionClient.remove_client(self._topic)
        self._client = None

    def on_pause(self):
        """Cancel the active goal if the behavior is paused."""
        try:
            if self._client and self._client.is_available(self._topic) and not self._client.has_result(self._topic):
                self._client.cancel(self._topic)
                Logger.logwarn(f"Canceled follow joint trajectory command from '{self.name}'")
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Action client already closed - {self._topic}\n{exc}')

    def on_resume(self, userdata):
        """Re-send the goal when resuming the state."""
        Logger.logwarn(f"Resending follow joint trajectory from '{self.name}'")
        self.on_enter(userdata)

    def execute(self, userdata):
        """Monitor action status and publish cached outputs."""
        if self._error:
            return 'failed'
        if self._return is not None:
            userdata.error_string = self._error_string
            return self._return

        if self._verbose and self._client.has_feedback(self._topic):
            feedback = self._client.get_feedback(self._topic)
            Logger.loginfo(f'Current desired MultiDOFJointTrajectoryPoint: {feedback.multi_dof_desired}')
            Logger.loginfo(f'Current actual MultiDOFJointTrajectoryPoint: {feedback.multi_dof_actual}')
            Logger.loginfo(f'Current error in MultiDOFJointTrajectoryPoint: {feedback.multi_dof_error}')

        if self._client.has_result(self._topic):
            result = self._client.get_result(self._topic)
            self._error_string = self._format_result_message(result.error_code, result.error_string)

            if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
                self._return = 'done'
            elif result.error_code == FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED:
                self._return = 'path_tolerance_violated'
            elif result.error_code == FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED:
                self._return = 'goal_tolerance_violated'
            elif result.error_code == FollowJointTrajectory.Result.OLD_HEADER_TIMESTAMP:
                self._return = 'old_header_timestamp'
            elif result.error_code == FollowJointTrajectory.Result.INVALID_JOINTS:
                self._return = 'invalid_joints'
            elif result.error_code == FollowJointTrajectory.Result.INVALID_GOAL:
                self._return = 'invalid_goal'
            else:
                self._return = 'failed'
        elif self._client.get_state(self._topic) == GoalStatus.STATUS_ABORTED:
            self._error_string = f'FollowJointTrajectory - {self.name} request aborted by action server'
            self._return = 'failed'
        elif self._client.get_state(self._topic) == GoalStatus.STATUS_CANCELED:
            self._error_string = f'FollowJointTrajectory - {self.name} request canceled by action server'
            self._return = 'failed'
        elif self._node.get_clock().now().nanoseconds - self._start_time.nanoseconds > self._timeout.nanoseconds:
            self._error_string = f'FollowJointTrajectory - timeout waiting for result from {self._topic}'
            self._return = 'timeout'

        return self._return

    def on_enter(self, userdata):
        """Validate userdata and send the action goal."""
        self._return = None
        self._error = False
        self._error_string = None
        self._start_time = self._node.get_clock().now()

        trajectory = self._coerce_multi_dof_trajectory(userdata)
        if trajectory is None:
            return
        self._action_goal.multi_dof_trajectory = trajectory

        goal_tolerance = self._coerce_joint_tolerances(userdata, 'joint_goal_tolerances')
        if goal_tolerance is None:
            return
        path_tolerance = self._coerce_joint_tolerances(userdata, 'joint_path_tolerances')
        if path_tolerance is None:
            return

        self._action_goal.goal_tolerance = goal_tolerance
        self._action_goal.path_tolerance = path_tolerance

        if not self._validate_tolerance_lengths(
            len(self._action_goal.multi_dof_trajectory.joint_names),
            len(self._action_goal.path_tolerance),
            len(self._action_goal.goal_tolerance),
        ):
            return

        elapsed = self._node.get_clock().now() - Time.from_msg(self._action_goal.multi_dof_trajectory.header.stamp)
        if self._max_delay is not None and elapsed > self._max_delay:
            self._error = True
            self._return = 'failed'
            self._error_string = (
                f"'{self.name}' - stale trajectory - "
                f'{elapsed.nanoseconds / 1.0e9:.3f} > {self._max_delay.nanoseconds / 1.0e9:.3f} '
                f"for '{self._topic}'"
            )
            Logger.logerr(self._error_string)
            return

        self._action_goal.multi_dof_trajectory.header.stamp = self._node.get_clock().now().to_msg()
        self._start_time = self._node.get_clock().now()

        try:
            self._client.send_goal(self._topic, self._action_goal, wait_duration=self._timeout_sec)
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Failed to send the FollowJointTrajectory multi-DOF goal:\n  {type(exc)} - {exc}')
            self._error = True

    def on_exit(self, userdata):
        """Cancel the active goal if the state exits before completion."""
        if self._client and not self._client.has_result(self._topic):
            self._client.cancel(self._topic)
            Logger.loginfo('Cancelled active action goal.')

    def _coerce_multi_dof_trajectory(self, userdata):
        """Return a copied multi-DOF trajectory from userdata or `None` on failure."""
        if 'joint_trajectory' not in userdata:
            self._error = True
            self._return = 'failed'
            Logger.logerr('FollowJointTrajectoryMultiDofState requires the userdata.joint_trajectory key')
            return None

        if isinstance(userdata.joint_trajectory, MultiDOFJointTrajectory):
            return copy.deepcopy(userdata.joint_trajectory)
        if isinstance(userdata.joint_trajectory, RobotTrajectory):
            return copy.deepcopy(userdata.joint_trajectory.multi_dof_joint_trajectory)

        self._error = True
        self._return = 'failed'
        Logger.logerr(
            'FollowJointTrajectoryMultiDofState requires userdata.joint_trajectory to be a '
            f'MultiDOFJointTrajectory or RobotTrajectory, not {type(userdata.joint_trajectory).__name__}'
        )
        return None

    def _coerce_joint_tolerances(self, userdata, key):
        """Return copied joint tolerances from userdata or `None` on failure."""
        if key not in userdata:
            self._error = True
            self._return = 'failed'
            Logger.logerr(f'FollowJointTrajectoryMultiDofState requires the userdata.{key} key')
            return None

        tolerances = userdata[key]
        if not tolerances:
            return []
        if isinstance(tolerances[0], JointTolerance):
            return copy.deepcopy(tolerances)

        try:
            return [JointTolerance(position=float(tolerance)) for tolerance in tolerances]
        except (TypeError, ValueError) as exc:
            self._error = True
            self._return = 'failed'
            Logger.logerr(
                f'FollowJointTrajectoryMultiDofState requires userdata.{key} to be a list of '
                f'JointTolerance values or numeric positions: {exc}'
            )
            return None

    def _validate_tolerance_lengths(self, joint_count, path_count, goal_count):
        """Validate that the number of tolerances matches the trajectory joint count."""
        if joint_count != path_count:
            self._error = True
            self._return = 'failed'
            Logger.logerr(
                f'{self.name} - invalid number of path constraints {path_count} vs. {joint_count} for {self._topic}'
            )
        if joint_count != goal_count:
            self._error = True
            self._return = 'failed'
            Logger.logerr(
                f'{self.name} - invalid number of goal constraints {goal_count} vs. {joint_count} for {self._topic}'
            )
        return not self._error

    def _format_result_message(self, error_code, error_string):
        """Return a readable status message for the action result."""
        label_map = {
            FollowJointTrajectory.Result.SUCCESSFUL: 'reached goal',
            FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED: 'path tolerance violated',
            FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED: 'goal tolerance violated',
            FollowJointTrajectory.Result.OLD_HEADER_TIMESTAMP: 'old header timestamp',
            FollowJointTrajectory.Result.INVALID_JOINTS: 'invalid joints',
            FollowJointTrajectory.Result.INVALID_GOAL: 'invalid goal',
        }
        label = label_map.get(error_code, 'unsuccessful result')
        return (
            f'FollowJointTrajectory - {self.name} {label} for {self._topic} '
            f'(error code {error_code})\n{error_string}'
        )
