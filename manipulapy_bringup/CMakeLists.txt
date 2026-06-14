cmake_minimum_required(VERSION 3.8)
project(manipulapy_bringup)

# STUB — launch/rviz files pending design Section 4.
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch rviz config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
