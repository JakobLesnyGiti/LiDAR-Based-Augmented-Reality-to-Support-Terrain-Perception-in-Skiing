FROM ubuntu:24.04

# ------------------------------------------------------------
# Build arguments: Livox network configuration
# ------------------------------------------------------------

# IP address of the Raspberry Pi Ethernet interface
ARG LIVOX_HOST_IP=192.168.1.10

# IP address of the MID360 sensor
ARG LIVOX_SENSOR_IP=192.168.1.180

# ------------------------------------------------------------
# Environment
# ------------------------------------------------------------

ENV DEBIAN_FRONTEND=noninteractive
ENV HOME=/root

USER root
SHELL ["/bin/bash", "-c"]
WORKDIR /workspace

# ------------------------------------------------------------
# Step 1: Install basic system tools
# ------------------------------------------------------------

RUN apt-get update && apt-get install -y \
    apt-utils \
    software-properties-common \
    curl \
    git \
    cmake \
    build-essential \
    && add-apt-repository universe \
    && apt-get update \
    && rm -rf /var/lib/apt/lists/*

# ------------------------------------------------------------
# Step 2: Set up ROS 2 Jazzy
# ------------------------------------------------------------

RUN export ROS_APT_SOURCE_VERSION=$(curl -s \
        https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F "tag_name" \
        | awk -F\" '{print $4}') \
    && curl -L -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb" \
    && dpkg -i /tmp/ros2-apt-source.deb \
    && rm /tmp/ros2-apt-source.deb \
    && apt-get update \
    && apt-get upgrade -y \
    && apt-get install -y \
        ros-jazzy-desktop \
        ros-dev-tools \
        ros-jazzy-pcl-ros \
        python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

RUN rosdep init \
    && rosdep update

# Source ROS 2 automatically in interactive shells
RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc

# ------------------------------------------------------------
# Step 3: Set up Livox ROS Driver 2
# ------------------------------------------------------------

RUN mkdir -p /root/ws_livox/src \
    && cd /root/ws_livox/src \
    && git clone https://github.com/Livox-SDK/livox_ros_driver2.git \
    && cd livox_ros_driver2 \
    && cp package_ROS2.xml package.xml

# ------------------------------------------------------------
# Step 4: Install Livox-SDK2
# ------------------------------------------------------------

RUN cd /root \
    && git clone https://github.com/Livox-SDK/Livox-SDK2.git \
    && sed -i '/#include <atomic>/a #include <cstdint>' \
        /root/Livox-SDK2/sdk_core/comm/define.h \
    && sed -i '/#include <map>/a #include <cstdint>' \
        /root/Livox-SDK2/sdk_core/logger_handler/file_manager.h \
    && cd /root/Livox-SDK2 \
    && mkdir -p build \
    && cd build \
    && cmake .. \
    && make -j2 \
    && make install \
    && echo "/usr/local/lib" > /etc/ld.so.conf.d/livox-sdk.conf \
    && ldconfig

RUN sed -i '/"multicast_ip"/d' \
    /root/Livox-SDK2/samples/livox_lidar_quick_start/mid360_config.json

# ------------------------------------------------------------
# Step 5: Build Livox ROS Driver 2
# ------------------------------------------------------------

RUN source /opt/ros/jazzy/setup.bash \
    && cd /root/ws_livox/src/livox_ros_driver2 \
    && ./build.sh jazzy

# ------------------------------------------------------------
# Step 6: Configure Livox network
#
# Host / Raspberry Pi: LIVOX_HOST_IP
# MID360 sensor:       LIVOX_SENSOR_IP
#
# This is the configuration file actually loaded by ROS.
# ------------------------------------------------------------

RUN CONFIG="/root/ws_livox/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360_config.json" \
    && test -f "$CONFIG" \
    && sed -Ei \
        "s/(\"(cmd_data_ip|push_msg_ip|point_data_ip|imu_data_ip)\"[[:space:]]*:[[:space:]]*\")[^\"]+/\1${LIVOX_HOST_IP}/g" \
        "$CONFIG" \
    && sed -Ei \
        "s/(\"ip\"[[:space:]]*:[[:space:]]*\")[^\"]+/\1${LIVOX_SENSOR_IP}/g" \
        "$CONFIG" \
    && echo "Configured MID360 network:" \
    && grep -nE \
        'cmd_data_ip|push_msg_ip|point_data_ip|imu_data_ip|^[[:space:]]*"ip"' \
        "$CONFIG"

# ------------------------------------------------------------
# Step 7: Register locally installed packages with rosdep
# ------------------------------------------------------------

RUN echo "yaml file:///root/local-rosdep.yaml" \
        > /etc/ros/rosdep/sources.list.d/50-local.list \
    && echo -e "livox_ros_driver2:\n  ubuntu: []" \
        > /root/local-rosdep.yaml \
    && rosdep update

# ------------------------------------------------------------
# Step 8: Set up and build FAST-LIO2
# ------------------------------------------------------------

RUN mkdir -p /root/fastlio_ws/src \
    && cd /root/fastlio_ws/src \
    && git clone --recursive https://github.com/Ericsii/FAST_LIO_ROS2.git \
    && source /opt/ros/jazzy/setup.bash \
    && source /root/ws_livox/install/setup.bash \
    && cd /root/fastlio_ws \
    && rosdep install --from-paths src --ignore-src -r -y \
    && colcon build --symlink-install \
    && rm -rf /root/fastlio_ws/log

# ------------------------------------------------------------
# Step 9: Set up and build Unity ROS-TCP-Endpoint
# ------------------------------------------------------------

RUN mkdir -p /root/unity_ros2_ws/src \
    && cd /root/unity_ros2_ws/src \
    && git clone -b dev-ros2 \
        https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git \
        ros_tcp_endpoint

RUN source /opt/ros/jazzy/setup.bash \
    && cd /root/unity_ros2_ws \
    && colcon build

# ------------------------------------------------------------
# Step 10: Source all workspaces automatically
# ------------------------------------------------------------

RUN echo "source /root/ws_livox/install/setup.bash" \
        >> /etc/bash.bashrc \
    && echo "source /root/fastlio_ws/install/setup.bash" \
        >> /etc/bash.bashrc \
    && echo "source /root/unity_ros2_ws/install/setup.bash" \
        >> /etc/bash.bashrc

# ------------------------------------------------------------
# Step 11: Python dependencies for raspi_processing
# ------------------------------------------------------------

RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-numpy \
    python3-scipy \
    python3-sklearn \
    python3-psutil \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --break-system-packages \
    orjson

# ------------------------------------------------------------
# Step 12: Extra debugging and networking tools
# ------------------------------------------------------------

RUN apt-get update && apt-get install -y \
    bash \
    nano \
    vim \
    iproute2 \
    iputils-ping \
    net-tools \
    wireless-tools \
    network-manager \
    && rm -rf /var/lib/apt/lists/*