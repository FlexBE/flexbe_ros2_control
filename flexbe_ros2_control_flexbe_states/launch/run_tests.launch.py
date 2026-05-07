from os.path import join

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    """FlexBE states testing."""
    flexbe_testing_dir = get_package_share_directory('flexbe_testing')
    flexbe_states_test_dir = get_package_share_directory('flexbe_ros2_control_flexbe_states')

    path = join(flexbe_states_test_dir, "tests")

    testcases = ""
    testcases += join(path, "parallel_gripper_command_state_import_only.test") + "\n"
    testcases += join(path, "query_trajectory_state_state_import_only.test") + "\n"
    testcases += join(path, "follow_joint_trajectory_multi_dof_state_import_only.test") + "\n"
    testcases += join(path, "list_hardware_interfaces_state_import_only.test") + "\n"
    testcases += join(path, "set_hardware_component_state_state_import_only.test") + "\n"
    testcases += join(path, "configure_controller_state_import_only.test") + "\n"
    testcases += join(path, "list_active_controllers_state_import_only.test") + "\n"
    testcases += join(path, "list_controllers_state_import_only.test") + "\n"
    testcases += join(path, "follow_joint_trajectory_state_import_only.test") + "\n"
    testcases += join(path, "gripper_command_state_import_only.test") + "\n"
    testcases += join(path, "single_joint_position_state_import_only.test") + "\n"
    testcases += join(path, "list_controller_types_state_import_only.test") + "\n"
    testcases += join(path, "reload_controller_libraries_state_import_only.test") + "\n"
    testcases += join(path, "query_calibration_state_state_import_only.test") + "\n"
    testcases += join(path, "switch_controller_state_import_only.test") + "\n"
    testcases += join(path, "point_head_state_import_only.test") + "\n"
    testcases += join(path, "list_hardware_components_state_import_only.test") + "\n"
    testcases += join(path, "load_controller_state_import_only.test") + "\n"
    testcases += join(path, "query_controller_state_state_import_only.test") + "\n"
    testcases += join(path, "execute_motion_primitive_sequence_state_import_only.test") + "\n"
    testcases += join(path, "unload_controller_state_import_only.test") + "\n"


    return LaunchDescription([
        DeclareLaunchArgument(
            "pkg",
            default_value="flexbe_ros2_control_flexbe_states"
        ),
        DeclareLaunchArgument(
            "testcases",
            default_value=testcases
        ),
        DeclareLaunchArgument(
            "compact_format",
            default_value='true'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                join(flexbe_testing_dir, "launch", "flexbe_testing.launch.py")
            ),
            launch_arguments={
                'package': LaunchConfiguration("pkg"),
                'compact_format': LaunchConfiguration("compact_format"),
                'testcases': LaunchConfiguration("testcases"),
            }.items()
        )
    ])
