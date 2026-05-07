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

"""Gripper command FlexBE state."""

from action_msgs.msg import GoalStatus

from control_msgs.action import GripperCommand

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyActionClient

from rclpy.duration import Duration


class GripperCommandState(EventState):
    """
    State used to execute a GripperCommand action.

    -- verbose           bool        Log action feedback while the goal is running.
                                     (default: False)
    -- timeout           double      How long to wait on the action response.
                                     (default: 5.0 seconds)
    -- wait_duration     double      How long to wait for the action server.
                                     Use 0.0 to wait indefinitely.
    -- action_name       string      Action name for the GripperCommand action.
                                     (default: '/gripper_cmd')
    -- controller_name   string      Name of the controller namespace.
                                     (default: '/gripper_action_controller')

    ># goal_position     double      Gripper gap size in meters.
    ># max_effort        double      Maximum effort allowed for the gripper in Newtons.

    #> current_position  double      Current gripper gap size in meters.
    #> current_effort    double      Current effort exerted in Newtons.
    #> error_string      string      Human-readable description of any failure.

    <= stalled                       The gripper stalled.
    <= reached_goal                  The gripper reached the goal position.
    <= failed                        The gripper failed to reach the goal position.
    <= timeout                  Action result did not return in time.
    """

    def __init__(
        self,
        verbose=False,
        timeout=5.0,
        wait_duration=5.0,
        action_name='/gripper_cmd',
        controller_name='/gripper_action_controller',
    ):
        """Initialize the state and cache the action configuration."""
        super().__init__(
            input_keys=['goal_position', 'max_effort'],
            output_keys=['current_position', 'current_effort', 'error_string'],
            outcomes=['stalled', 'reached_goal', 'failed', 'timeout'],
        )

        self._verbose = verbose
        self._timeout = Duration(seconds=timeout)
        self._timeout_sec = wait_duration
        self._topic = f'{controller_name}{action_name}'

        self._client = None
        self._error = False
        self._return = None
        self._start_time = None
        self._curr_pos = None
        self._curr_eff = None
        self._error_string = None

        ProxyActionClient.initialize(GripperCommandState._node)

    def on_start(self):
        """Create the shared action client when the behavior starts."""
        self._client = ProxyActionClient({self._topic: GripperCommand}, wait_duration=0.0)

    def on_stop(self):
        """Remove the shared action client when the behavior stops."""
        ProxyActionClient.remove_client(self._topic)
        self._client = None

    def on_pause(self):
        """Cancel the active goal if the behavior is paused."""
        try:
            if self._client and self._client.is_available(self._topic) and not self._client.has_result(self._topic):
                self._client.cancel(self._topic)
                Logger.logwarn(f"Canceled gripper command from '{self.name}'")
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Action client already closed - {self._topic}\n{exc}')

    def on_resume(self, userdata):
        """Re-send the goal when resuming the state."""
        Logger.logwarn(f"Resending gripper command from '{self.name}'")
        self.on_enter(userdata)

    def execute(self, userdata):
        """Monitor the action status and publish cached outputs."""
        if self._error:
            return 'failed'
        if self._return is not None:
            userdata.current_position = self._curr_pos
            userdata.current_effort = self._curr_eff
            userdata.error_string = self._error_string
            return self._return

        if self._verbose and self._client.has_feedback(self._topic):
            feedback = self._client.get_feedback(self._topic)
            Logger.loginfo(f'Current position: {feedback.position}')
            Logger.loginfo(f'Current effort: {feedback.effort}')
            Logger.loginfo('Gripper is stalled' if feedback.stalled else 'Gripper is not stalled')

        if self._client.has_result(self._topic):
            result = self._client.get_result(self._topic)
            Logger.loginfo('Result received')
            self._curr_pos = result.position
            self._curr_eff = result.effort
            # Direct writes are load-bearing: the early return below bypasses the cached-return
            # path on this cycle, so position and effort would not reach userdata otherwise.
            userdata.current_position = result.position
            userdata.current_effort = result.effort

            if result.stalled:
                self._return = 'stalled'
                self._error_string = 'stalled'

            elif result.reached_goal:
                self._return = 'reached_goal'

            else:
                self._return = 'failed'
                self._error_string = 'failed'
            userdata.error_string = self._error_string

            return self._return

        if self._client.get_state(self._topic) == GoalStatus.STATUS_ABORTED:
            self._error_string = f'GripperCommandState - {self.name} request aborted by action server'
            self._return = 'failed'
        elif self._client.get_state(self._topic) == GoalStatus.STATUS_CANCELED:
            self._error_string = f'GripperCommandState - {self.name} request canceled'
            self._return = 'failed'
        elif self._node.get_clock().now().nanoseconds - self._start_time.nanoseconds > self._timeout.nanoseconds:
            self._return = 'timeout'

        userdata.error_string = self._error_string

        return self._return

    def on_enter(self, userdata):
        """Validate userdata and send the action goal."""
        self._return = None
        self._error = False
        self._curr_pos = None
        self._curr_eff = None
        self._error_string = None
        self._start_time = self._node.get_clock().now()

        goal = GripperCommand.Goal()

        if 'goal_position' not in userdata:
            self._error = True
            Logger.logerr('GripperCommandState requires the userdata.goal_position key')
        elif isinstance(userdata.goal_position, (float, int)):
            goal.command.position = float(userdata.goal_position)
        else:
            self._error = True
            Logger.logwarn(f'Input is {type(userdata.goal_position).__name__}. Expects an int or a float.')

        if 'max_effort' not in userdata:
            self._error = True
            Logger.logerr('GripperCommandState requires the userdata.max_effort key')
        elif isinstance(userdata.max_effort, (int, float)):
            goal.command.max_effort = float(userdata.max_effort)
        else:
            self._error = True
            Logger.logwarn(f'Input is {type(userdata.max_effort).__name__}. Expects an int or a float.')

        if self._error:
            return

        try:
            self._client.send_goal(self._topic, goal, wait_duration=self._timeout_sec)
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Failed to send the Gripper Command goal:\n  {type(exc)} - {exc}')
            self._error = True

    def on_exit(self, userdata):
        """Cancel the active goal if the state exits before completion."""
        if self._client and not self._client.has_result(self._topic):
            self._client.cancel(self._topic)
            Logger.loginfo('Cancelled active action goal.')
