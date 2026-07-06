FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive

SHELL ["/bin/bash", "-c"]

# ------------------------------------------------------------------
# Install dependencies
# ------------------------------------------------------------------

RUN apt-get update && apt-get install -y \
    python3-colcon-common-extensions \
    python3-pip \
    git \
    wget \
    curl \
    nano \
    ros-humble-ros-gz-bridge \
    ros-humble-ros-gz-sim \
    && rm -rf /var/lib/apt/lists/*

# ------------------------------------------------------------------
# Install Python packages
# ------------------------------------------------------------------

RUN pip3 install \
    mavsdk

# ------------------------------------------------------------------
# Create workspace
# ------------------------------------------------------------------

WORKDIR /ros_ws

RUN mkdir -p src

# ------------------------------------------------------------------
# Copy package
# ------------------------------------------------------------------

COPY . /ros_ws/src/drone_system

# ------------------------------------------------------------------
# Build
# ------------------------------------------------------------------

RUN source /opt/ros/humble/setup.bash && \
    cd /ros_ws && \
    colcon build --symlink-install

# ------------------------------------------------------------------
# Source ROS automatically
# ------------------------------------------------------------------

RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && \
    echo "source /ros_ws/install/setup.bash" >> ~/.bashrc

CMD ["/bin/bash"]