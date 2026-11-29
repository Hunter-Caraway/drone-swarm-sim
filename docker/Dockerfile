# syntax=docker/dockerfile:1
# Lean sim image: Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + ros_gz + RViz2.
# No PX4 / XRCE / px4_msgs — the swarm-search proof project uses simple kinematic drones
# controlled directly in Gazebo. Pins come from docker/versions.env.
ARG UBUNTU_IMAGE=ubuntu:24.04
FROM ${UBUNTU_IMAGE}
ARG ROS_DISTRO=jazzy
ARG GZ_DISTRO=harmonic
ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 ROS_DISTRO=${ROS_DISTRO} GZ_DISTRO=${GZ_DISTRO}

RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl gnupg lsb-release sudo git build-essential cmake \
      python3 python3-pip python3-venv \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 + Gazebo apt repos
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" > /etc/apt/sources.list.d/ros2.list \
 && curl -sSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" > /etc/apt/sources.list.d/gazebo-stable.list

# ROS 2 base + ros_gz bridge + RViz2 + Gazebo Harmonic. Display stack covers both XWayland (xcb) and native Wayland (qtwayland).
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-ros-base \
      ros-${ROS_DISTRO}-ros-gz \
      ros-${ROS_DISTRO}-rviz2 \
      ros-${ROS_DISTRO}-rmw-fastrtps-cpp \
      ros-${ROS_DISTRO}-tf2-ros ros-${ROS_DISTRO}-tf-transformations \
      python3-colcon-common-extensions python3-numpy python3-yaml python3-transforms3d \
      gz-${GZ_DISTRO} \
      libgl1-mesa-dri libegl1 libegl-mesa0 mesa-utils libglx-mesa0 libgles2 vulkan-tools \
      qtwayland5 libqt5gui5 x11-utils x11-apps \
      net-tools iproute2 procps \
    && rm -rf /var/lib/apt/lists/*

# Fast DDS without shared-memory transport: a killed node leaves no /dev/shm/fastrtps_* to go stale [ENG].
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    GZ_VERSION=${GZ_DISTRO}
WORKDIR /work
CMD ["bash"]
