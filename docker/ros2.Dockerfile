# ==============================================================================
# warehouse_amr_system - ROS 2 Jazzy + Gazebo Harmonic + Nav2 + Open-RMF Image
# Base: Ubuntu 24.04 (ros:jazzy)
# ==============================================================================
FROM ros:jazzy

ARG USER_UID=1000
ARG USER_GID=1000
ARG USERNAME=amr

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy
ENV LANG=en_US.UTF-8
ENV LC_ALL=en_US.UTF-8
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV GZ_VERSION=harmonic

# Install core ROS 2 Jazzy, Gazebo Harmonic, Nav2, EKF, and Open-RMF packages
# Major.minor constraints verified against ROS 2 Jazzy apt repository on 2026-12-25
RUN apt-get update && apt-get install -y --no-install-recommends \
    locales \
    curl \
    git \
    python3-pip \
    python3-pytest \
    python3-yaml \
    python3-numpy \
    python3-pil \
    python3-psutil \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-jazzy-rmw-cyclonedds-cpp=2.2.* \
    ros-jazzy-ros-gz=1.0.* \
    ros-jazzy-navigation2=1.3.* \
    ros-jazzy-nav2-bringup=1.3.* \
    ros-jazzy-robot-localization=3.8.* \
    ros-jazzy-xacro=2.2.* \
    ros-jazzy-joint-state-publisher=2.4.* \
    ros-jazzy-tf-transformations \
    ros-jazzy-rmf-dev=0.1.* \
    ros-jazzy-rmf-fleet-adapter=2.7.* \
    ros-jazzy-rmf-fleet-adapter-python=2.7.* \
    ros-jazzy-rmf-traffic-ros2=2.7.* \
    ros-jazzy-rmf-task-ros2=2.7.* \
    ros-jazzy-rmf-building-map-tools=1.9.* \
    ros-jazzy-rmf-demos-tasks=2.4.* \
    ros-jazzy-rmf-battery=0.3.* \
    ros-jazzy-rmf-visualization=2.3.* \
    mesa-utils \
    libgl1 \
    libegl1 \
    && locale-gen en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

# Install FastAPI / WebSocket / graph Python packages (pinned; keep Debian pytest intact for colcon test)
RUN pip3 install --no-cache-dir --break-system-packages \
    fastapi==0.115.6 \
    uvicorn[standard]==0.34.0 \
    pydantic==2.10.4 \
    httpx==0.28.1 \
    websockets==14.1 \
    networkx==3.4.2

# Non-root user matching host UID/GID cleanly without --privileged
RUN if getent passwd ${USER_UID} >/dev/null 2>&1; then \
      userdel -r $(getent passwd ${USER_UID} | cut -d: -f1) || true; \
    fi && \
    if getent group ${USER_GID} >/dev/null 2>&1; then \
      groupdel $(getent group ${USER_GID} | cut -d: -f1) || true; \
    fi && \
    groupadd --gid ${USER_GID} ${USERNAME} && \
    useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME}

WORKDIR /workspace
RUN mkdir -p /workspace/ros2_ws/build /workspace/ros2_ws/install /workspace/ros2_ws/log /workspace/benchmarks/logs && \
    chown -R ${USERNAME}:${USERNAME} /workspace

COPY docker/entrypoint.sh /usr/local/bin/amr-entrypoint.sh
RUN chmod +x /usr/local/bin/amr-entrypoint.sh

USER ${USERNAME}
ENTRYPOINT ["/usr/local/bin/amr-entrypoint.sh"]
CMD ["bash"]
