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

"""Parallel gripper command FlexBE state."""

from action_msgs.msg import GoalStatus

from control_msgs.action import ParallelGripperCommand

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyActionClient

from rclpy.duration import Duration


class ParallelGripperCommandState(EventState):
    """
    State used to execute a ParallelGripperCommand action.

    -- joint_name         string      Name of the joint being controlled.
    -- max_effort         double      Maximum effort allowed for the gripper.
                                      (optional)
    -- max_velocity       double      Maximum velocity allowed for the gripper.
                                      (optional)
    -- verbose            bool        Log action feedback while the goal is running.
                                      (default: False)
    -- timeout            double      How long to wait on the action response.
                                      (default: 5.0 seconds)
    -- action_name        string      Action name for the ParallelGripperCommand action.
                                      (default: '/gripper_cmd')
    -- controller_name    string      Name of the controller namespace.
                                      (default: '/gripper_action_controller')

    ># goal_position      double      Gripper gap size in meters or radians.

    #> current_position   double      Current gripper gap size in meters or radians.
    #> current_effort     double      Current effort exerted.
    #> current_velocity   double      Current gripper velocity.
    #> error_string       string      Human-readable description of any failure.

    <= stalled                        The gripper stalled.
    <= reached_goal                   The gripper reached the goal position.
    <= failed                         The gripper failed to reach the goal position.
    <= timeout                   The action call timed out before a result was received.
    """

    def __init__(
        self,
        joint_name=None,
        max_effort=None,
        max_velocity=None,
        verbose=False,
        timeout=5.0,
        action_name='/gripper_cmd',
        controller_name='/gripper_action_controller',
    ):
        """Initialize the state and cache the action configuration."""
        super().__init__(
            input_keys=['goal_position'],
            output_keys=['current_position', 'current_effort', 'current_velocity', 'error_string'],
            outcomes=['stalled', 'reached_goal', 'failed', 'timeout'],
        )

        self._timeout = Duration(seconds=timeout)
        self._timeout_sec = timeout
        self._topic = f'{controller_name}{action_name}'
        self._verbose = verbose

        self._client = None
        self._error = False
        self._start_time = None
        self._return = None
        self._pos = None
        self._eff = None
        self._vel = None
        self._error_string = None

        self._action_goal = ParallelGripperCommand.Goal()
        self._action_goal.command.name = [joint_name]
        if max_effort is not None:
            self._action_goal.command.effort = [float(max_effort)]
        if max_velocity is not None:
            self._action_goal.command.velocity = [float(max_velocity)]

        ProxyActionClient.initialize(ParallelGripperCommandState._node)

    def on_start(self):
        """Create the shared action client when the behavior starts."""
        self._client = ProxyActionClient({self._topic: ParallelGripperCommand}, wait_duration=0.0)

    def on_stop(self):
        """Remove the shared action client when the behavior stops."""
        ProxyActionClient.remove_client(self._topic)
        self._client = None

    def on_pause(self):
        """Cancel the active goal if the behavior is paused."""
        try:
            if self._client and self._client.is_available(self._topic) and not self._client.has_result(self._topic):
                self._client.cancel(self._topic)
                Logger.logwarn(f"Canceled parallel gripper command from '{self.name}'")
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Action client already closed - {self._topic}\n{exc}')

    def on_resume(self, userdata):
        """Re-send the goal when resuming the state."""
        Logger.logwarn(f"Resending parallel gripper command from '{self.name}'")
        self.on_enter(userdata)

    def execute(self, userdata):
        """Monitor the action status and publish cached outputs."""
        if self._error:
            return 'failed'
        if self._return is not None:
            userdata.current_position = self._pos
            userdata.current_effort = self._eff
            userdata.current_velocity = self._vel
            userdata.error_string = self._error_string
            return self._return

        if self._verbose and self._client.has_feedback(self._topic):
            Logger.loginfo('Feedback received')
            feedback = self._client.get_feedback(self._topic)
            Logger.loginfo(f'Current joint position: {feedback.state.position}')
            Logger.loginfo(f'Current joint effort: {feedback.state.effort}')
            Logger.loginfo(f'Current joint velocity: {feedback.state.velocity}')

        if self._client.has_result(self._topic):
            Logger.loginfo('Result received')
            result = self._client.get_result(self._topic)
            self._pos = self._first_or_none(result.state.position)
            self._vel = self._first_or_none(result.state.velocity)
            self._eff = self._first_or_none(result.state.effort)

            # Direct writes are load-bearing: the early return below bypasses the cached-return
            # path on this cycle, so position, effort, and velocity would not reach userdata otherwise.
            userdata.current_position = self._pos
            userdata.current_effort = self._eff
            userdata.current_velocity = self._vel

            if result.stalled:
                self._return = 'stalled'
            elif result.reached_goal:
                self._return = 'reached_goal'
            else:
                self._return = 'failed'
            return self._return

        if self._client.get_state(self._topic) == GoalStatus.STATUS_ABORTED:
            self._error_string = f'ParallelGripperCommandState - {self.name} request aborted by action server'
            self._return = 'failed'
        elif self._client.get_state(self._topic) == GoalStatus.STATUS_CANCELED:
            self._error_string = f'ParallelGripperCommandState - {self.name} request canceled'
            self._return = 'failed'
        elif self._node.get_clock().now().nanoseconds - self._start_time.nanoseconds > self._timeout.nanoseconds:
            self._return = 'timeout'

        return self._return

    def on_enter(self, userdata):
        """Validate userdata and send the action goal."""
        self._return = None
        self._error = False
        self._pos = None
        self._vel = None
        self._eff = None
        self._error_string = None
        self._start_time = self._node.get_clock().now()

        if 'goal_position' not in userdata:
            self._error = True
            Logger.logerr('ParallelGripperCommandState requires the userdata.goal_position key')
        elif isinstance(userdata.goal_position, (float, int)):
            self._action_goal.command.position = [float(userdata.goal_position)]
        else:
            self._error = True
            Logger.logwarn(f'Input is {type(userdata.goal_position).__name__}. Expects an int or a float.')

        if self._error:
            return
        try:
            self._client.send_goal(self._topic, self._action_goal, wait_duration=self._timeout_sec)
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Failed to send the Parallel Gripper Command goal:\n  {type(exc)} - {exc}')
            self._error = True

    def on_exit(self, userdata):
        """Cancel the active goal if the state exits before completion."""
        if self._client and not self._client.has_result(self._topic):
            self._client.cancel(self._topic)
            Logger.loginfo('Cancelled active action goal.')

    def _first_or_none(self, values):
        """Return the first sequence element or `None` when empty."""
        return values[0] if values else None
