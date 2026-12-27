# Development and CI environment. The repo is mounted or checked out, not copied in.
FROM osrf/ros:jazzy-desktop

RUN apt-get update \
  && apt-get install -y --no-install-recommends \
    python3-venv \
    ros-jazzy-moveit \
    ros-jazzy-moveit-resources-panda-description \
    ros-jazzy-moveit-resources-panda-moveit-config \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-rviz-visual-tools \
  && rm -rf /var/lib/apt/lists/*

# ManipulaPy needs NumPy 2, Jazzy's apt has 1.26. The venv shadows it for
# manipulapy_node only; rclpy still comes from the system packages.
# Pinned to the versions the tests ran with, so that a new release cannot change results.
RUN python3 -m venv --system-site-packages /opt/manipulapy_venv \
  && /opt/manipulapy_venv/bin/pip install --no-cache-dir \
    ManipulaPy==1.5.1 numba==0.67.0 numpy==2.5.5 scipy==1.18.1
ENV MANIPULAPY_QUIET=1
