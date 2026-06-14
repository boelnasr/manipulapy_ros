cmake_minimum_required(VERSION 3.8)
project(manipulapy_moveit_config)

# STUB — config files (SRDF, kinematics.yaml, controllers.yaml) pending design Section 4.
find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
