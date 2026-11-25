# syntax=docker/dockerfile:1
# WP-01: Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + PX4 SITL + XRCE-DDS Agent (+ bridges). Pins come from docker/versions.env.
ARG UBUNTU_IMAGE=ubuntu:24.04
FROM ${UBUNTU_IMAGE}
ARG ROS_DISTRO=jazzy
ARG GZ_DISTRO=harmonic
ARG PX4_TAG
ARG PX4_MSGS_REF
ARG XRCE_AGENT_REF
ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 ROS_DISTRO=${ROS_DISTRO} GZ_DISTRO=${GZ_DISTRO}

RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl gnupg lsb-release sudo git build-essential cmake ninja-build \
      python3 python3-pip python3-venv software-properties-common wget \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 + Gazebo apt repos
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" > /etc/apt/sources.list.d/ros2.list \
 && curl -sSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" > /etc/apt/sources.list.d/gazebo-stable.list

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-ros-base ros-${ROS_DISTRO}-ros-gz ros-${ROS_DISTRO}-joy \
      ros-${ROS_DISTRO}-rosbridge-suite ros-${ROS_DISTRO}-foxglove-bridge \
      ros-${ROS_DISTRO}-rmw-fastrtps-cpp \
      python3-colcon-common-extensions python3-rosdep \
      gz-${GZ_DISTRO} joystick \
      libgl1-mesa-dri libegl1 libegl-mesa0 mesa-utils-bin libgl1 libglx-mesa0 libgles2 vulkan-tools \
      libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl \
      xvfb net-tools iproute2 procps netcat-openbsd \
    && rm -rf /var/lib/apt/lists/*

# Micro XRCE-DDS Agent (one shared agent; per-vehicle namespaces via PX4 side)
RUN git clone --depth 1 --branch ${XRCE_AGENT_REF} https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/xrce \
 && cmake -S /tmp/xrce -B /tmp/xrce/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
 && cmake --build /tmp/xrce/build -j"$(nproc)" && cmake --install /tmp/xrce/build && ldconfig && rm -rf /tmp/xrce

# px4_msgs matching the PX4 tag
RUN mkdir -p /opt/px4_msgs_ws/src && git clone --depth 1 --branch ${PX4_MSGS_REF} https://github.com/PX4/px4_msgs.git /opt/px4_msgs_ws/src/px4_msgs \
 && . /opt/ros/${ROS_DISTRO}/setup.sh && cd /opt/px4_msgs_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && rm -rf build log

# PX4-Autopilot SITL (built, gz standalone mode at run time)
RUN git clone --depth 1 --branch ${PX4_TAG} https://github.com/PX4/PX4-Autopilot.git /opt/PX4-Autopilot \
 && cd /opt/PX4-Autopilot && git submodule update --init --recursive --depth 1 --jobs 8 \
 && (cd platforms/nuttx/NuttX/nuttx && git fetch --quiet --tags origin) \
 && (cd platforms/nuttx/NuttX/apps && git fetch --quiet --tags origin || true)
# Not using Tools/setup/ubuntu.sh: its pip step collides with Debian-installed numpy. Install only the SITL build deps (PROVISIONAL list).
RUN apt-get update && apt-get install -y --no-install-recommends python3-dev python3-setuptools python3-wheel python3-numpy \
      libxml2-dev libxml2-utils libssl-dev rsync unzip zip gperf ccache \
    && rm -rf /var/lib/apt/lists/* \
 && python3 -m pip install --break-system-packages --ignore-installed kconfiglib jinja2 jsonschema pyyaml 'empy>=3.3,<4' packaging toml \
      pyros-genmsg pyserial 'pyulog>=0.5.0' future six cerberus pkgconfig psutil
RUN cd /opt/PX4-Autopilot && make px4_sitl_default -j"$(nproc)" \
 && git -C /opt/PX4-Autopilot rev-parse HEAD > /opt/PX4-Autopilot/.built_sha

# 'empty' world = PX4 default world renamed, so --world empty maps to PX4_GZ_WORLD=empty
RUN mkdir -p /opt/worlds && sed 's/<world name="default">/<world name="empty">/' /opt/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf > /opt/worlds/empty.sdf \
 && grep -q 'world name="empty"' /opt/worlds/empty.sdf

COPY docker/scripts/ /opt/swarm_scripts/
COPY docker/hud/ /opt/hud/
# WP-23: single source lives in swarm_bringup; copied here for the single-vehicle path (sim_up.sh), which does not mount the repo.
COPY src/swarm_bringup/swarm_bringup/battery_stall_detector.py /opt/swarm_scripts/
RUN chmod +x /opt/swarm_scripts/*

ENV PX4_DIR=/opt/PX4-Autopilot \
    GZ_SIM_RESOURCE_PATH=/opt/PX4-Autopilot/Tools/simulation/gz/models:/opt/PX4-Autopilot/Tools/simulation/gz/worlds:/opt/worlds \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# ^ WP-23: Fast DDS without the shared-memory transport (no /dev/shm/fastrtps_* to go stale after a node kill) [ENG].
WORKDIR /work
CMD ["bash"]
