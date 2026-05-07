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

"""Point head FlexBE state."""

from action_msgs.msg import GoalStatus

from control_msgs.action import PointHead

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyActionClient

from geometry_msgs.msg import PointStamped

from rclpy.duration import Duration


class PointHeadState(EventState):
    """
    State used to execute a PointHead action.

    This aligns a pointing axis with a target in space.

    -- pointing_axis     Vector3      Axis of the head that should align with the target.
    -- pointing_frame    string       Frame in which the axis is defined.
    -- max_velocity      double       Maximum velocity allowed for the head motion.
    -- min_duration      double       Minimum duration allowed for the movement.
    -- verbose           bool         Log action feedback while the goal is running.
                                      (default: False)
    -- timeout           double       How long to wait on the action response.
                                      (default: 5.0 seconds)
    -- action_name       string       Action name for the PointHead action.
                                      (default: '/point_head')
    -- controller_name   string       Name of the controller namespace.
                                      (default: '/head_controller')

    ># target            PointStamped  Target point in space that the head should point toward.

    #> error_string     string        Human-readable description of any failure.

    <= done                       The action completed successfully.
    <= failed                         The action failed or the input data was invalid.
    <= timeout                   The action did not complete within the timeout.
    """

    def __init__(
        self,
        pointing_axis,
        pointing_frame,
        max_velocity,
        min_duration,
        verbose=False,
        timeout=5.0,
        action_name='/point_head',
        controller_name='/head_controller',
    ):
        """Initialize the state and cache the action configuration."""
        super().__init__(
            input_keys=['target'],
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

        self._action_goal = PointHead.Goal()
        self._action_goal.pointing_axis = pointing_axis
        self._action_goal.pointing_frame = pointing_frame
        self._action_goal.min_duration = Duration(seconds=min_duration).to_msg()
        self._action_goal.max_velocity = max_velocity

        ProxyActionClient.initialize(PointHeadState._node)

    def on_start(self):
        """Create the shared action client when the behavior starts."""
        self._client = ProxyActionClient({self._topic: PointHead}, wait_duration=0.0)

    def on_stop(self):
        """Remove the shared action client when the behavior stops."""
        ProxyActionClient.remove_client(self._topic)
        self._client = None

    def on_pause(self):
        """Cancel the active goal if the behavior is paused."""
        try:
            if self._client and self._client.is_available(self._topic) and not self._client.has_result(self._topic):
                self._client.cancel(self._topic)
                Logger.logwarn(f"Canceled point head command from '{self.name}'")
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Action client already closed - {self._topic}\n{exc}')

    def on_resume(self, userdata):
        """Re-send the goal when resuming the state."""
        Logger.logwarn(f"Resending point head command from '{self.name}'")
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
            Logger.loginfo(f'Current pointing angle error: {feedback.pointing_angle_error}')

        if self._client.get_state(self._topic) == GoalStatus.STATUS_SUCCEEDED:
            self._return = 'done'
        elif self._client.get_state(self._topic) == GoalStatus.STATUS_ABORTED:
            self._error_string = f'PointHeadState - {self.name} request aborted by action server'
            self._return = 'failed'
        elif self._client.get_state(self._topic) == GoalStatus.STATUS_CANCELED:
            self._error_string = f'PointHeadState - {self.name} request canceled'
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

        if 'target' not in userdata:
            self._error = True
            Logger.logerr('PointHeadState requires the userdata.target key')
        elif isinstance(userdata.target, PointStamped):
            self._action_goal.target = userdata.target
        else:
            self._error = True
            Logger.logerr(
                f'The userdata.target key must be of type PointStamped, '
                f'not {type(userdata.target).__name__}'
            )

        if self._error:
            return

        try:
            self._client.send_goal(self._topic, self._action_goal, wait_duration=self._timeout_sec)
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Failed to send the PointHead goal:\n  {type(exc)} - {exc}')
            self._error = True

    def on_exit(self, userdata):
        """Cancel the active goal if the state exits before completion."""
        if self._client and not self._client.has_result(self._topic):
            self._client.cancel(self._topic)
            Logger.loginfo('Cancelled active action goal.')
