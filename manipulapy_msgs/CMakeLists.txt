cmake_minimum_required(VERSION 3.8)
project(manipulapy_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# NOTE: interface contents are stubs pending design Section 3 (node/service surface).
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SolveIK.srv"
  "srv/ComputeDynamics.srv"
  "msg/Manipulability.msg"
  "action/PlanTrajectory.action"
  DEPENDENCIES std_msgs geometry_msgs trajectory_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
