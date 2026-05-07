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

"""Execute motion primitive sequence FlexBE state."""

from action_msgs.msg import GoalStatus

from control_msgs.action import ExecuteMotionPrimitiveSequence
from control_msgs.msg import MotionPrimitiveSequence

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyActionClient

from rclpy.duration import Duration


class ExecuteMotionPrimitiveSequenceState(EventState):
    """
    State used to execute a sequence of motion primitives.

    This state sends a `MotionPrimitiveSequence` to the
    `ExecuteMotionPrimitiveSequence` action server.

    -- verbose          bool                      Log action feedback while the goal is running.
                                                 (default: False)
    -- timeout          double                    How long to wait on the action response.
                                                 (default: 5.0 seconds)
    -- action_name      string                    Action name for the motion primitive action.
                                                 (default: '/execute_motion_primitive')
    -- controller_name  string                    Name of the controller namespace.
                                                 (default: '/motion_primitive_controller')

    ># trajectory       MotionPrimitiveSequence   Sequence of motion primitives to execute.

    #> error_string     string                    Human-readable description of any failure.

    <= done                                 Motion primitive sequence executed successfully.
    <= failed                                     Motion primitive sequence failed to execute.
    <= invalid_goal                               Provided goal was invalid.
    <= old_header_timestamp                       Trajectory header timestamp was too old.
    <= timeout                               Action result did not return in time.
    """

    def __init__(
        self,
        verbose=False,
        timeout=5.0,
        action_name='/execute_motion_primitive',
        controller_name='/motion_primitive_controller',
    ):
        """Initialize the state and cache the action configuration."""
        super().__init__(
            input_keys=['trajectory'],
            output_keys=['error_string'],
            outcomes=['done', 'failed', 'invalid_goal', 'old_header_timestamp', 'timeout'],
        )

        self._verbose = verbose
        self._timeout = Duration(seconds=timeout)
        self._timeout_sec = timeout
        self._topic = f'{controller_name}{action_name}'

        self._client = None
        self._error = False
        self._return = None
        self._start_time = None
        self._error_string = None

        ProxyActionClient.initialize(ExecuteMotionPrimitiveSequenceState._node)

    def on_start(self):
        """Create the shared action client when the behavior starts."""
        self._client = ProxyActionClient(
            {self._topic: ExecuteMotionPrimitiveSequence},
            wait_duration=0.0,
        )

    def on_stop(self):
        """Remove the shared action client when the behavior stops."""
        ProxyActionClient.remove_client(self._topic)
        self._client = None

    def on_pause(self):
        """Cancel the active goal if the behavior is paused."""
        try:
            if self._client and self._client.is_available(self._topic) and not self._client.has_result(self._topic):
                self._client.cancel(self._topic)
                Logger.logwarn(f"Canceled motion primitive sequence from '{self.name}'")
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Action client already closed - {self._topic}\n{exc}')

    def on_resume(self, userdata):
        """Re-send the goal when resuming the state."""
        Logger.logwarn(f"Resending motion primitive sequence from '{self.name}'")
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
            Logger.loginfo(f'Current index in motion sequence: {feedback.current_primitive_index}')

        if self._client.has_result(self._topic):
            result = self._client.get_result(self._topic)
            Logger.loginfo('Result received')
            self._error_string = result.error_string
            # Direct write is load-bearing: the early return below bypasses the cached-return
            # path on this cycle, so the result string would not reach userdata otherwise.
            userdata.error_string = result.error_string

            if result.error_code == ExecuteMotionPrimitiveSequence.Result.SUCCESSFUL:
                self._return = 'done'
            elif result.error_code == ExecuteMotionPrimitiveSequence.Result.INVALID_GOAL:
                self._return = 'invalid_goal'
            elif result.error_code == ExecuteMotionPrimitiveSequence.Result.OLD_HEADER_TIMESTAMP:
                self._return = 'old_header_timestamp'
            else:
                Logger.logwarn(f'Unrecognized error code: {result.error_code}')
                self._return = 'failed'
            return self._return

        if self._client.get_state(self._topic) == GoalStatus.STATUS_ABORTED:
            self._error_string = f'ExecuteMotionPrimitiveSequenceState - {self.name} request aborted by action server'
            self._return = 'failed'
        elif self._client.get_state(self._topic) == GoalStatus.STATUS_CANCELED:
            self._error_string = f'ExecuteMotionPrimitiveSequenceState - {self.name} request canceled'
            self._return = 'failed'
        elif self._node.get_clock().now().nanoseconds - self._start_time.nanoseconds > self._timeout.nanoseconds:
            self._return = 'timeout'

        return self._return

    def on_enter(self, userdata):
        """Validate userdata and send the action goal."""
        self._return = None
        self._error_string = None
        self._error = False

        if 'trajectory' not in userdata:
            self._error = True
            Logger.logerr('ExecuteMotionPrimitiveSequenceState requires the userdata.trajectory key')
            return
        if not isinstance(userdata.trajectory, MotionPrimitiveSequence):
            Logger.logerr(
                f'userdata.trajectory must be of type MotionPrimitiveSequence, '
                f'not {type(userdata.trajectory).__name__}'
            )
            self._error = True
            return

        goal = ExecuteMotionPrimitiveSequence.Goal()
        goal.trajectory = userdata.trajectory
        # No max_delay age guard: MotionPrimitiveSequence carries no header timestamp,
        # so client-side staleness checking is not possible.  The action server handles
        # age validation and returns OLD_HEADER_TIMESTAMP via the result code if needed.
        self._start_time = self._node.get_clock().now()

        try:
            self._client.send_goal(self._topic, goal, wait_duration=self._timeout_sec)
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logwarn(f'Failed to send the ExecuteMotionPrimitiveSequence goal:\n  {type(exc)} - {exc}')
            self._error = True

    def on_exit(self, userdata):
        """Cancel the active goal if the state exits before completion."""
        if self._client and not self._client.has_result(self._topic):
            self._client.cancel(self._topic)
            Logger.loginfo('Cancelled active action goal.')
