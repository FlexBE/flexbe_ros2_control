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

"""Configure controller FlexBE state."""

from controller_manager_msgs.srv import ConfigureController

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyServiceCaller

from rclpy.duration import Duration


class ConfigureControllerState(EventState):
    """
    State used to configure a single controller in the controller manager.

    Pass the controller name in as userdata.

    -- timeout          double      How long to wait for configured confirmation.
                                    (default: 5.0 seconds)
    -- wait_duration    double      How long to wait for the service to appear.
                                    Use 0.0 to wait indefinitely.
    -- service_name     string      Service name for the ConfigureController service.
                                    (default: '/configure_controller')
    -- manager_name     string      Name of the controller manager namespace.
                                    (default: '/controller_manager')

    ># controller_name  string      Name of the controller to configure.

    <= done                         Controller was configured successfully.
    <= failed                       Controller could not be configured.
    <= timeout                 Service call did not return in time.
    <= unavailable                  Service did not become available in time.
    """

    def __init__(
        self,
        timeout=5.0,
        wait_duration=5.0,
        service_name='/configure_controller',
        manager_name='/controller_manager',
    ):
        """Initialize the state and cache the service request."""
        super().__init__(
            input_keys=['controller_name'],
            outcomes=['done', 'failed', 'timeout', 'unavailable'],
        )

        self._timeout_duration = Duration(seconds=timeout)
        self._wait_duration = Duration(seconds=wait_duration)
        self._full_service_name = f'{manager_name}{service_name}'

        self._service = None
        self._start_time = None
        self._return = None
        self._service_called = False
        self._srv_result = None
        self._srv_request = ConfigureController.Request()

        ProxyServiceCaller.initialize(ConfigureControllerState._node)

    def on_start(self):
        """Create the shared service proxy when the behavior starts."""
        self._service = ProxyServiceCaller(
            {self._full_service_name: ConfigureController},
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
                if self._srv_result.ok:
                    self._return = 'done'
                else:
                    Logger.logerr(f'{self._name}: failed to configure the controller')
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
        if 'controller_name' not in userdata:
            Logger.logerr(f"{self._name}: Missing required userdata key 'controller_name'")
            self._return = 'failed'
            return

        self._srv_request.name = userdata.controller_name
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
