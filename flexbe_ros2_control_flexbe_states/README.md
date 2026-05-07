# flexbe_ros2_control_flexbe_states

This package provides FlexBE state implementations for ROS 2 control and controller manager workflows. The states wrap common control actions and services such as loading controllers, switching controllers, querying controller state, sending trajectory goals, and commanding grippers.

The package includes launch files and FlexBE test descriptors for validating the states with the FlexBE testing framework.

## Contents

- `flexbe_ros2_control_flexbe_states/`: Python implementations of the FlexBE states
- `launch/`: Launch descriptions for running the package tests
- `tests/`: FlexBE test descriptors and related test helpers

## Test Launch

Use `launch/run_tests.launch.py` to run the package's FlexBE test suite through `flexbe_testing`.

## Publication