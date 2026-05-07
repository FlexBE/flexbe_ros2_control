cmake_minimum_required(VERSION 3.8)
project(flexbe_ros2_control_flexbe_states)


find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/ros_log)

  ament_add_pytest_test(test_flake8 tests/test_flake8.py)
  ament_add_pytest_test(test_pep257 tests/test_pep257.py)
  ament_add_pytest_test(test_copyright tests/test_copyright.py)
  ament_add_pytest_test(test_state_docstrings tests/test_state_docstrings.py)

  ament_add_pytest_test(test_follow_joint_trajectory_state
    tests/test_follow_joint_trajectory_state.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  )
  ament_add_pytest_test(test_list_active_controllers_state
    tests/test_list_active_controllers_state.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  )
  ament_add_pytest_test(run_colcon_test tests/run_colcon_test.py
    ENV ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_log
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}
    TIMEOUT 120
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  )
endif()

install (DIRECTORY
    launch
    DESTINATION share/${PROJECT_NAME}
)

install (DIRECTORY
    tests
    DESTINATION share/${PROJECT_NAME}
    PATTERN "__pycache__" EXCLUDE
    PATTERN "*.pyc" EXCLUDE
    PATTERN ".pytest_cache" EXCLUDE
)

# Install Python modules
ament_python_install_package(${PROJECT_NAME})
ament_package()
