# KR3 platform images (student/dev/CI). NOT for the RSI loop on the cell PC - run that natively.
#
#   docker build -f docker/Dockerfile -t kr3:humble .                  # L0 (mock + MoveIt)
#   docker build -f docker/Dockerfile --target sim-gz -t kr3:humble-gz . # + Gazebo Fortress (L1)
#
# Base image already contains ROS 2 Humble, MoveIt 2, ros2_control and ros2_controllers.
ARG BASE_IMAGE=moveit/moveit2:humble-release

# Dev/sim runtime for scripts/sim.sh (workspace mounted, not copied):
#   docker build -f docker/Dockerfile --target dev -t kr3:dev .
# Adds the MCAP storage plugin so recorded bags open directly in Foxglove, and ping/ip: the
# supervisor link check (ping 172.31.1.147) and kuka_net_check run inside this image (mode:=real).
FROM ${BASE_IMAGE} AS dev
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-rosbag2-storage-mcap \
      iputils-ping iproute2 \
 && rm -rf /var/lib/apt/lists/*

# L1 physics SIL (mode:=gz): dev + Gazebo Fortress and its ros2_control plugin.
#   docker build -f docker/Dockerfile --target dev-gz -t kr3:dev-gz .
FROM dev AS dev-gz
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-ros-gz ros-humble-ign-ros2-control \
 && rm -rf /var/lib/apt/lists/*

FROM ${BASE_IMAGE} AS base
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
# Set INSTALL_ROSDEP=0 when packages.ros.org is unreachable; the base image covers L0.
ARG INSTALL_ROSDEP=1
WORKDIR /ws
COPY . /ws/src/kr3_platform
RUN if [ "$INSTALL_ROSDEP" = "1" ]; then \
      apt-get update && (rosdep update || true) && \
      rosdep install --from-paths src --ignore-src -y -r --skip-keys "kuka_rsi_driver" && \
      rm -rf /var/lib/apt/lists/*; \
    fi
RUN source /opt/ros/humble/setup.bash && colcon build --event-handlers console_direct- \
 && echo "source /ws/install/setup.bash" >> /root/.bashrc
COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "kr3_bringup", "cell.launch.xml", "mode:=mock"]

FROM base AS sim-gz
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-ros-gz ros-humble-ign-ros2-control \
 && rm -rf /var/lib/apt/lists/*
