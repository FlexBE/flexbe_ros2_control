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

"""Query calibration state FlexBE state."""

from control_msgs.srv import QueryCalibrationState

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyServiceCaller

from rclpy.duration import Duration


class QueryCalibrationStateState(EventState):
    """
    State to query whether a device is calibrated.

    -- timeout          double      How long to wait for the service response.
                                    (default: 5.0 seconds)
    -- wait_duration    double      How long to wait for the service to appear.
                                    Use 0.0 to wait indefinitely.
    -- service_name     string      Service name for the QueryCalibrationState service.
                                    (default: '/camera/get_calibration_status')

    <= calibrated                   Device is calibrated.
    <= uncalibrated                 Device is not calibrated.
    <= timeout                 Service call did not return in time.
    <= unavailable                  Service did not become available in time.
    <= failed                       Service call failed.
    """

    def __init__(
        self,
        timeout=5.0,
        wait_duration=5.0,
        service_name='/camera/get_calibration_status',
    ):
        """Initialize the state and cache the service request."""
        super().__init__(outcomes=['calibrated', 'uncalibrated', 'timeout', 'unavailable', 'failed'])

        self._timeout_duration = Duration(seconds=timeout)
        self._wait_duration = Duration(seconds=wait_duration)
        self._service_name = service_name

        self._service = None
        self._start_time = None
        self._return = None
        self._service_called = False
        self._srv_result = None
        self._srv_request = QueryCalibrationState.Request()

        ProxyServiceCaller.initialize(QueryCalibrationStateState._node)

    def on_start(self):
        """Create the shared service proxy when the behavior starts."""
        self._service = ProxyServiceCaller(
            {self._service_name: QueryCalibrationState},
            wait_duration=0.0,
        )

    def on_stop(self):
        """Remove the shared service proxy when the behavior stops."""
        ProxyServiceCaller.remove_client(self._service_name)
        self._service = None

    def execute(self, userdata):
        """Monitor service availability and publish the cached outcome."""
        if self._return is not None:
            return self._return

        if self._service_called:
            if self._service.done(self._service_name):
                self._srv_result = self._service.result(self._service_name)
                Logger.loginfo(f'Service call returned, is calibrated? {self._srv_result.is_calibrated}')
                self._return = 'calibrated' if self._srv_result.is_calibrated else 'uncalibrated'
            elif (
                self._node.get_clock().now().nanoseconds - self._start_time.nanoseconds
                > self._timeout_duration.nanoseconds
            ):
                self._return = 'timeout'
                Logger.logerr(f'{self._name}: Service {self._service_name} call timed out!')
        elif self._service.is_available(self._service_name, wait_duration=0.0):
            Logger.loginfo(f'{self._name}: Service {self._service_name} is now available - making service call!')
            self._do_service_call()
        elif (
            self._node.get_clock().now().nanoseconds - self._start_time.nanoseconds
            > self._wait_duration.nanoseconds
        ):
            self._return = 'unavailable'
            Logger.logerr(f'{self._name}: Service {self._service_name} is unavailable!')

        return self._return

    def on_enter(self, userdata):
        """Reset state and start the request if the service is available."""
        self._start_time = self._node.get_clock().now()
        self._return = None
        self._service_called = False
        try:
            if self._service.is_available(self._service_name, wait_duration=0.0):
                self._do_service_call()
            else:
                Logger.logwarn(f'{self._name}: Service {self._service_name} is not yet available ...')
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logerr(f'{self._name}: Service {self._service_name} exception {type(exc)} - {exc}')
            self._return = 'failed'

    def _do_service_call(self):
        """Make the service call using async non-blocking."""
        try:
            Logger.loginfo(f'{self._name}: Calling service {self._service_name} ...')
            self._srv_result = self._service.call_async(
                self._service_name,
                self._srv_request,
                wait_duration=0.0,
            )
            self._start_time = self._node.get_clock().now()
            self._service_called = True
        except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
            Logger.logerr(f'{self._name}: Service {self._service_name} exception {type(exc)} - {exc}')
            self._return = 'failed'
