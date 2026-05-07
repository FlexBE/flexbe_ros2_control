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

"""Set hardware component state FlexBE state."""

from controller_manager_msgs.srv import SetHardwareComponentState

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyServiceCaller

from lifecycle_msgs.msg import State

from rclpy.duration import Duration


class SetHardwareComponentStateState(EventState):
    """
    State to set the lifecycle state of a hardware component.

    -- timeout          double      How long to wait for hardware component state confirmation.
                                    (default: 5.0 seconds)
    -- wait_duration    double      How long to wait for the service to appear.
                                    Use 0.0 to wait indefinitely.
    -- service_name     string      Service name for the SetHardwareComponentState service.
                                    (default: '/set_hardware_component_state')
    -- manager_name     string      Name of the controller manager namespace.
                                    (default: '/controller_manager')

    ># component_name   string      Name of the hardware component.
    ># target_state     int         Target lifecycle state id.

    #> current_state    string      Current state of the hardware component returned by the service.

    <= done                         Component reached the target state successfully.
    <= failed                       Component failed to reach the target state.
    <= timeout                 Service call did not return in time.
    <= unavailable                  Service did not become available in time.
    """

    def __init__(
        self,
        timeout=5.0,
        wait_duration=5.0,
        service_name='/set_hardware_component_state',
        manager_name='/controller_manager',
    ):
        """Initialize the state and cache the service request."""
        super().__init__(
            input_keys=['component_name', 'target_state'],
            output_keys=['current_state'],
            outcomes=['done', 'failed', 'timeout', 'unavailable'],
        )

        self._state_id_to_name = {
            State.PRIMARY_STATE_UNKNOWN: 'unknown',
            State.PRIMARY_STATE_UNCONFIGURED: 'unconfigured',
            State.PRIMARY_STATE_INACTIVE: 'inactive',
            State.PRIMARY_STATE_ACTIVE: 'active',
            State.PRIMARY_STATE_FINALIZED: 'finalized',
            State.TRANSITION_STATE_CONFIGURING: 'configuring',
            State.TRANSITION_STATE_CLEANINGUP: 'cleaningup',
            State.TRANSITION_STATE_SHUTTINGDOWN: 'shuttingdown',
            State.TRANSITION_STATE_ACTIVATING: 'activating',
            State.TRANSITION_STATE_DEACTIVATING: 'deactivating',
            State.TRANSITION_STATE_ERRORPROCESSING: 'errorprocessing',
        }
        self._timeout_duration = Duration(seconds=timeout)
        self._wait_duration = Duration(seconds=wait_duration)
        self._full_service_name = f'{manager_name}{service_name}'

        self._service = None
        self._start_time = None
        self._return = None
        self._service_called = False
        self._srv_result = None
        self._srv_request = SetHardwareComponentState.Request()

        ProxyServiceCaller.initialize(SetHardwareComponentStateState._node)

    def on_start(self):
        """Create the shared service proxy when the behavior starts."""
        self._service = ProxyServiceCaller(
            {self._full_service_name: SetHardwareComponentState},
            wait_duration=0.0,
        )

    def on_stop(self):
        """Remove the shared service proxy when the behavior stops."""
        ProxyServiceCaller.remove_client(self._full_service_name)
        self._service = None

    def execute(self, userdata):
        """Monitor service availability and publish the cached outcome."""
        if self._return is not None:
            return self._return

        if self._service_called:
            if self._service.done(self._full_service_name):
                self._srv_result = self._service.result(self._full_service_name)
                Logger.loginfo(f'Service call returned, result {self._srv_result.ok}')
                userdata.current_state = self._format_state_label(self._srv_result.state)
                if self._srv_result.ok:
                    self._return = 'done'
                else:
                    Logger.logerr(f'{self._name}: failed to reach the target state')
                    self._return = 'failed'
            elif (
                self._node.get_clock().now().nanoseconds - self._start_time.nanoseconds
                > self._timeout_duration.nanoseconds
            ):
                self._return = 'timeout'
                Logger.logerr(f'{self._name}: Service {self._full_service_name} call timed out!')
        elif self._service.is_available(self._full_service_name, wait_duration=0.0):
            Logger.loginfo(f'{self._name}: Service {self._full_service_name} is now available - making service call!')
            self._do_service_call()
        elif (
            self._node.get_clock().now().nanoseconds - self._start_time.nanoseconds
            > self._wait_duration.nanoseconds
        ):
            self._return = 'unavailable'
            Logger.logerr(f'{self._name}: Service {self._full_service_name} is unavailable!')

        return self._return

    def on_enter(self, userdata):
        """Reset state, validate userdata, and start the request when possible."""
        self._start_time = self._node.get_clock().now()
        self._return = None
        self._service_called = False

        if 'component_name' not in userdata:
            Logger.logerr(f'{self._name}: userdata.component_name is not set')
            self._return = 'failed'
            return
        if not isinstance(userdata.component_name, str):
            Logger.logerr(
                f'{self._name}: userdata.component_name must be a string, not a '
                f'{type(userdata.component_name).__name__}'
            )
            self._return = 'failed'
            return
        self._srv_request.name = userdata.component_name

        if 'target_state' not in userdata:
            Logger.logerr(f'{self._name}: userdata.target_state is not set')
            self._return = 'failed'
            return
        if not isinstance(userdata.target_state, int):
            Logger.logerr(
                f'{self._name}: userdata.target_state must be an int, not a '
                f'{type(userdata.target_state).__name__}'
            )
            self._return = 'failed'
            return

        self._srv_request.target_state.id = userdata.target_state
        Logger.loginfo(
            f'{self._name}: Setting component {self._srv_request.name} to target state '
            f"{self._state_id_to_name.get(self._srv_request.target_state.id, 'unknown')} "
            f'({self._srv_request.target_state.id})'
        )

        try:
            if self._service.is_available(self._full_service_name, wait_duration=0.0):
                self._do_service_call()
            else:
                Logger.logwarn(f'{self._name}: Service {self._full_service_name} is not yet available ...')
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logerr(f'{self._name}: Service {self._full_service_name} exception {type(exc)} - {exc}')
            self._return = 'failed'

    def _do_service_call(self):
        """Make the service call using async non-blocking."""
        try:
            Logger.loginfo(f'{self._name}: Calling service {self._full_service_name} ...')
            self._srv_result = self._service.call_async(
                self._full_service_name,
                self._srv_request,
                wait_duration=0.0,
            )
            self._start_time = self._node.get_clock().now()
            self._service_called = True
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logerr(f'{self._name}: Service {self._full_service_name} exception {type(exc)} - {exc}')
            self._return = 'failed'

    def _format_state_label(self, state):
        """Return a readable label for a lifecycle state message."""
        if state.label:
            return state.label
        return self._state_id_to_name.get(state.id, 'unknown')
