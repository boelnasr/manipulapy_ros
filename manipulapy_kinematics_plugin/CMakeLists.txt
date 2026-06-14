cmake_minimum_required(VERSION 3.8)
project(manipulapy_kinematics_plugin)

# STUB — plugin implementation pending the Python<->C++ boundary spike (design Section 2).
# The spike decides whether src/ embeds Python (pybind11) or forwards to a ROS service.

find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

# add_library(${PROJECT_NAME} SHARED src/manipulapy_kinematics_plugin.cpp)
# ament_target_dependencies(${PROJECT_NAME} moveit_core pluginlib rclcpp)
# pluginlib_export_plugin_description_file(moveit_core manipulapy_kinematics_plugin_description.xml)

ament_package()
