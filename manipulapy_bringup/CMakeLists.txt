cmake_minimum_required(VERSION 3.8)
project(manipulapy_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/example.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # isolated: its own ROS_DOMAIN_ID, so no other node can answer for this demo
  add_launch_test(test/test_demo.py TIMEOUT 180
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
endif()

ament_package()
