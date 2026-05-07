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

"""Switch controllers FlexBE state."""

from controller_manager_msgs.srv import SwitchController

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyServiceCaller

from rclpy.duration import Duration


class SwitchControllerState(EventState):
    """
    State to activate and deactivate controllers using the controller manager.

    -- timeout                 double      How long to wait for switched confirmation.
                                           (default: 5.0 seconds)
    -- wait_duration           double      How long to wait for the service to appear.
                                           Use 0.0 to wait indefinitely.
    -- strictness              int         Service strictness: BEST_EFFORT (1), STRICT (2),
                                           AUTO (3), or FORCE_AUTO (4).
                                           (default: STRICT)
    -- start_asap              bool        Whether the service should start as soon as possible.
                                           (default: False)
    -- service_timeout         double      Timeout associated with the service request.
                                           (default: 5.0 seconds)
    -- service_name            string      Service name for the SwitchController service.
                                           (default: '/switch_controller')
    -- manager_name            string      Name of the controller manager namespace.
                                           (default: '/controller_manager')

    ># activate_controllers    string[]    Names of the controllers to activate.
    ># deactivate_controllers  string[]    Names of the controllers to deactivate.

    #> message                 string      Message returned in the response.

    <= done                                Controllers were switched successfully.
    <= failed                              Controllers could not be switched.
    <= timeout                        Service call did not return in time.
    <= unavailable                         Service did not become available in time.
    """

    def __init__(
        self,
        timeout=5.0,
        wait_duration=5.0,
        strictness=SwitchController.Request.STRICT,
        start_asap=False,
        service_timeout=5.0,
        service_name='/switch_controller',
        manager_name='/controller_manager',
    ):
        """Initialize the state and cache the service request."""
        super().__init__(
            input_keys=['activate_controllers', 'deactivate_controllers'],
            output_keys=['message'],
            outcomes=['done', 'failed', 'timeout', 'unavailable'],
        )

        self._timeout_duration = Duration(seconds=timeout)
        self._wait_duration = Duration(seconds=wait_duration)
        self._full_service_name = f'{manager_name}{service_name}'

        strictness_map = {
            1: SwitchController.Request.BEST_EFFORT,
            2: SwitchController.Request.STRICT,
            3: SwitchController.Request.AUTO,
            4: SwitchController.Request.FORCE_AUTO,
        }
        self._strictness = strictness_map.get(strictness, SwitchController.Request.STRICT)
        if strictness not in strictness_map:
            Logger.logwarn(f'Invalid strictness {strictness} - falling back to STRICT default')

        self._start_asap = start_asap
        self._service_timeout = service_timeout

        self._service = None
        self._start_time = None
        self._return = None
        self._service_called = False
        self._srv_result = None
        self._srv_request = SwitchController.Request()
        self._srv_request.strictness = self._strictness
        self._srv_request.activate_asap = self._start_asap
        self._srv_request.timeout = Duration(seconds=self._service_timeout).to_msg()

        ProxyServiceCaller.initialize(SwitchControllerState._node)

    def on_start(self):
        """Create the shared service proxy when the behavior starts."""
        self._service = ProxyServiceCaller(
            {self._full_service_name: SwitchController},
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
                userdata.message = self._srv_result.message
                if self._srv_result.ok:
                    self._return = 'done'
                else:
                    Logger.logerr(f'{self._name}: failed to switch the controllers based on the set strictness')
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
        """Reset state and start the request if the service is available."""
        if 'activate_controllers' not in userdata or 'deactivate_controllers' not in userdata:
            Logger.logerr(
                f"{self._name}: Missing required userdata keys 'activate_controllers' and/or 'deactivate_controllers'"
            )
            self._return = 'failed'
            return

        self._srv_request.activate_controllers = userdata.activate_controllers
        self._srv_request.deactivate_controllers = userdata.deactivate_controllers

        self._start_time = self._node.get_clock().now()
        self._return = None
        self._service_called = False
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
            Logger.loginfo(f'{self._name}: Calling service {self._full_service_name}')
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
