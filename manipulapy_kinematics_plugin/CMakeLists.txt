cmake_minimum_required(VERSION 3.8)
project(manipulapy_kinematics_plugin)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(manipulapy_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_eigen REQUIRED)

add_library(${PROJECT_NAME} SHARED src/manipulapy_kinematics_plugin.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${manipulapy_msgs_TARGETS}
  ${moveit_core_TARGETS}
  pluginlib::pluginlib
  rclcpp::rclcpp
  tf2_eigen::tf2_eigen)
pluginlib_export_plugin_description_file(moveit_core manipulapy_kinematics_plugin_description.xml)

install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  # isolated: its own ROS_DOMAIN_ID, so the fake service never meets a real node
  ament_add_ros_isolated_gtest(test_plugin test/test_plugin.cpp
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  target_link_libraries(test_plugin
    ${manipulapy_msgs_TARGETS}
    ${moveit_core_TARGETS}
    ament_index_cpp::ament_index_cpp
    pluginlib::pluginlib
    rclcpp::rclcpp
    tf2_eigen::tf2_eigen)
endif()

ament_package()
