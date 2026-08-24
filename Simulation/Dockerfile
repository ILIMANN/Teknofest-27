FROM ros:foxy-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    iproute2 \
    kmod \
    python3-colcon-common-extensions \
    python3-numpy \
    ros-foxy-can-msgs \
    ros-foxy-can-dbc-parser \
    ros-foxy-gazebo-ros-pkgs \
    ros-foxy-robot-state-publisher \
    ros-foxy-ros2-socketcan \
    ros-foxy-xacro \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY src /workspace/src

RUN chmod +x /workspace/src/robotaksi_gazebo/scripts/*.py \
    /workspace/src/robotaksi_gazebo/scripts/*.sh

RUN . /opt/ros/foxy/setup.sh && colcon build --symlink-install

CMD ["bash"]
