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

"""Query trajectory state FlexBE state."""

from control_msgs.srv import QueryTrajectoryState

from flexbe_core import EventState, Logger
from flexbe_core.proxy import ProxyServiceCaller

from rclpy.duration import Duration


class QueryTrajectoryStateState(EventState):
    """
    State to query the trajectory of a controller.

    -- timeout          double      How long to wait for the service response.
                                    (default: 5.0 seconds)
    -- wait_duration    double      How long to wait for the service to appear.
                                    Use 0.0 to wait indefinitely.
    -- service_name     string      Service name for the QueryTrajectoryState service.
                                    (default: '/query_state')
    -- controller_name  string      Name of the controller namespace.
                                    (default: '/joint_trajectory_controller')

    #> message          string      Information about the success or error of the request.
    #> name             string[]    Trajectory names returned by the service.
    #> position         double[]    Trajectory positions returned by the service.
    #> velocity         double[]    Trajectory velocities returned by the service.
    #> acceleration     double[]    Trajectory accelerations returned by the service.

    <= done                      Trajectory information was returned successfully.
    <= failed                       Trajectory information request failed.
    <= timeout                 Service call did not return in time.
    <= unavailable                  Service did not become available in time.
    """

    def __init__(
        self,
        timeout=5.0,
        wait_duration=5.0,
        service_name='/query_state',
        controller_name='/joint_trajectory_controller',
    ):
        """Initialize the state and cache the service request."""
        super().__init__(
            output_keys=['message', 'name', 'position', 'velocity', 'acceleration'],
            outcomes=['done', 'failed', 'timeout', 'unavailable'],
        )

        self._timeout_duration = Duration(seconds=timeout)
        self._wait_duration = Duration(seconds=wait_duration)
        self._full_service_name = f'{controller_name}{service_name}'

        self._service = None
        self._start_time = None
        self._return = None
        self._service_called = False
        self._srv_result = None
        self._srv_request = QueryTrajectoryState.Request()

        ProxyServiceCaller.initialize(QueryTrajectoryStateState._node)

    def on_start(self):
        """Create the shared service proxy when the behavior starts."""
        self._service = ProxyServiceCaller(
            {self._full_service_name: QueryTrajectoryState},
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
                Logger.loginfo(f'Service call returned, result: {self._srv_result.message}')
                userdata.message = self._srv_result.message
                if self._srv_result.success:
                    userdata.name = self._srv_result.name
                    userdata.position = self._srv_result.position
                    userdata.velocity = self._srv_result.velocity
                    userdata.acceleration = self._srv_result.acceleration
                    self._return = 'done'
                else:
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
        self._start_time = self._node.get_clock().now()
        self._srv_request.time = self._node.get_clock().now().to_msg()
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
