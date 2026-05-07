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

"""Single joint position FlexBE state."""

from action_msgs.msg import GoalStatus

from control_msgs.action import SingleJointPosition

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyActionClient

from rclpy.duration import Duration


class SingleJointPositionState(EventState):
    """
    State used to execute a SingleJointPosition action.

    This sends a trajectory to move a single joint to a target position.

    -- max_velocity      double      Maximum velocity allowed for the joint.
    -- min_duration      double      Minimum duration allowed for the movement.
    -- verbose           bool        Log action feedback while the goal is running.
                                     (default: False)
    -- timeout           double      How long to wait on the action response.
                                     (default: 5.0 seconds)
    -- action_name       string      Action name for the SingleJointPosition action.
                                     (default: '/single_joint_position')
    -- controller_name   string      Name of the controller namespace.
                                     (default: '/joint_trajectory_controller')

    ># goal_position     double      Goal position for the joint.

    #> error_string     string       Human-readable description of any failure.

    <= done                       The joint reached the goal position successfully.
    <= failed                        The joint failed to reach the goal position.
    <= timeout                  Action result did not return in time.
    """

    def __init__(
        self,
        max_velocity,
        min_duration,
        verbose=False,
        timeout=5.0,
        action_name='/single_joint_position',
        controller_name='/joint_trajectory_controller',
    ):
        """Initialize the state and cache the action configuration."""
        super().__init__(
            input_keys=['goal_position'],
            output_keys=['error_string'],
            outcomes=['done', 'failed', 'timeout'],
        )

        self._timeout = Duration(seconds=timeout)
        self._timeout_sec = timeout
        self._topic = f'{controller_name}{action_name}'
        self._verbose = verbose

        self._client = None
        self._error = False
        self._start_time = None
        self._return = None
        self._error_string = None

        self._action_goal = SingleJointPosition.Goal()
        self._action_goal.min_duration = Duration(seconds=min_duration).to_msg()
        self._action_goal.max_velocity = max_velocity

        ProxyActionClient.initialize(SingleJointPositionState._node)

    def on_start(self):
        """Create the shared action client when the behavior starts."""
        self._client = ProxyActionClient({self._topic: SingleJointPosition}, wait_duration=0.0)

    def on_stop(self):
        """Remove the shared action client when the behavior stops."""
        ProxyActionClient.remove_client(self._topic)
        self._client = None

    def on_pause(self):
        """Cancel the active goal if the behavior is paused."""
        try:
            if self._client and self._client.is_available(self._topic) and not self._client.has_result(self._topic):
                self._client.cancel(self._topic)
                Logger.logwarn(f"Canceled single joint position command from '{self.name}'")
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Action client already closed - {self._topic}\n{exc}')

    def on_resume(self, userdata):
        """Re-send the goal when resuming the state."""
        Logger.logwarn(f"Resending single joint position command from '{self.name}'")
        self.on_enter(userdata)

    def execute(self, userdata):
        """Monitor the action status until the goal completes or times out."""
        if self._error:
            return 'failed'
        if self._return is not None:
            userdata.error_string = self._error_string
            return self._return

        if self._verbose and self._client.has_feedback(self._topic):
            feedback = self._client.get_feedback(self._topic)
            Logger.loginfo('Feedback received')
            Logger.loginfo(f'Current joint position: {feedback.position}')
            Logger.loginfo(f'Current joint error: {feedback.error}')
            Logger.loginfo(f'Current joint velocity: {feedback.velocity}')

        if self._client.get_state(self._topic) == GoalStatus.STATUS_SUCCEEDED:
            self._return = 'done'
        elif self._client.get_state(self._topic) == GoalStatus.STATUS_ABORTED:
            self._error_string = f'SingleJointPositionState - {self.name} request aborted by action server'
            self._return = 'failed'
        elif self._client.get_state(self._topic) == GoalStatus.STATUS_CANCELED:
            self._error_string = f'SingleJointPositionState - {self.name} request canceled'
            self._return = 'failed'
        elif self._node.get_clock().now().nanoseconds - self._start_time.nanoseconds > self._timeout.nanoseconds:
            self._return = 'timeout'

        return self._return

    def on_enter(self, userdata):
        """Validate userdata and send the action goal."""
        self._return = None
        self._error = False
        self._error_string = None
        self._start_time = self._node.get_clock().now()

        if 'goal_position' not in userdata:
            self._error = True
            Logger.logerr('SingleJointPositionState requires the userdata.goal_position key')
        elif isinstance(userdata.goal_position, (float, int)):
            self._action_goal.position = float(userdata.goal_position)
        else:
            self._error = True
            Logger.logwarn(f'Input is {type(userdata.goal_position).__name__}. Expects an int or a float.')

        if self._error:
            return

        try:
            self._client.send_goal(self._topic, self._action_goal, wait_duration=self._timeout_sec)
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Failed to send the SingleJointPosition goal:\n  {type(exc)} - {exc}')
            self._error = True

    def on_exit(self, userdata):
        """Cancel the active goal if the state exits before completion."""
        if self._client and not self._client.has_result(self._topic):
            self._client.cancel(self._topic)
            Logger.loginfo('Cancelled active action goal.')
