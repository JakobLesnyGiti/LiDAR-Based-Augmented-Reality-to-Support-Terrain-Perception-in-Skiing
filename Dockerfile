# ==================================================
# Base Image
# ==================================================
# Use Ubuntu 22.04 because ROS2 Humble is built for it
FROM ubuntu:22.04


# ==================================================
# Copy project files from git into the container to run those scripts
# ==================================================
# The entire project folder is copied into /root inside the container
COPY 1_Camera_Pointcloud_Alignment /root/1_Camera_Pointcloud_Alignment


# ==================================================
# Basic environment configuration
# ==================================================
# Prevents interactive prompts during apt installs
ENV DEBIAN_FRONTEND=noninteractive

# Ensures RUN commands are executed with bash instead of sh
SHELL ["/bin/bash", "-c"]


# ==================================================
# Install base system dependencies
# ==================================================
# These packages are required for compiling code,
# ROS development, and point cloud processing
RUN apt-get update && apt-get install -y \
    software-properties-common \
    locales \
    curl \
    gnupg2 \
    lsb-release \
    build-essential \
    cmake \
    git \
    wget \
    sudo \
    python3-pip \
    libeigen3-dev \
    libpcl-dev \
    && rm -rf /var/lib/apt/lists/*


# ==================================================
# Configure system locale
# ==================================================
# ROS tools expect UTF-8 locales
RUN locale-gen en_US en_US.UTF-8 && \
    update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

ENV LANG=en_US.UTF-8
ENV LC_ALL=en_US.UTF-8


# ==================================================
# Add ROS2 repository and install ROS2 Humble
# ==================================================
RUN add-apt-repository universe -y && \
    apt-get update && \
    apt-get install -y curl && \

    # Fetch latest ROS apt source release version
    export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}') && \

    # Download ROS apt source package
    curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb" && \

    # Install ROS repository configuration
    dpkg -i /tmp/ros2-apt-source.deb && \
    apt-get update && \
    apt-get upgrade -y && \

    # Install ROS2 Humble desktop and development tools
    apt-get install -y \
    ros-humble-desktop \
    ros-dev-tools \
    python3-rosdep \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*


# ==================================================
# Automatically source ROS2 environment
# ==================================================
# This makes ROS available in every new terminal session
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc


# ==================================================
# Initialize rosdep
# ==================================================
# rosdep installs missing ROS package dependencies
RUN rosdep init || true
RUN rosdep update


# ==================================================
# Create Livox workspace
# ==================================================
WORKDIR /root
RUN mkdir -p /root/ws_livox/src
WORKDIR /root/ws_livox/src


# ==================================================
# Clone Livox ROS2 driver
# ==================================================
RUN git clone https://github.com/Livox-SDK/livox_ros_driver2.git


# ==================================================
# Replace package.xml with ROS2 compatible version
# ==================================================
WORKDIR /root/ws_livox/src/livox_ros_driver2
RUN cp package_ROS2.xml package.xml


# ==================================================
# Install Livox SDK2
# ==================================================
WORKDIR /root
RUN git clone https://github.com/Livox-SDK/Livox-SDK2.git

WORKDIR /root/Livox-SDK2
RUN mkdir -p build
WORKDIR /root/Livox-SDK2/build

# Build and install the SDK
RUN cmake .. && make -j"$(nproc)" && make install


# ==================================================
# Build Livox ROS driver
# ==================================================
WORKDIR /root/ws_livox/src/livox_ros_driver2

RUN source /opt/ros/humble/setup.bash && \
    ./build.sh humble


# ==================================================
# Create FAST-LIO workspace
# ==================================================
WORKDIR /root
RUN mkdir -p /root/fastlio_ws/src
WORKDIR /root/fastlio_ws/src


# ==================================================
# Clone FAST-LIO ROS2 repository
# ==================================================
RUN git clone --recursive https://github.com/Ericsii/FAST_LIO_ROS2.git


# ==================================================
# Install FAST-LIO dependencies
# ==================================================
WORKDIR /root/fastlio_ws

RUN apt-get update && \
    source /opt/ros/humble/setup.bash && \
    rosdep install --from-paths src --ignore-src -r -y


# ==================================================
# Build FAST-LIO workspace
# ==================================================
RUN source /opt/ros/humble/setup.bash && \
    source /root/ws_livox/install/setup.bash && \
    colcon build --symlink-install


# ==================================================
# Automatically source workspaces
# ==================================================
RUN echo "source /root/ws_livox/install/setup.bash" >> /root/.bashrc && \
    echo "source /root/fastlio_ws/install/setup.bash" >> /root/.bashrc


# ==================================================
# Copy RViz configuration
# ==================================================
COPY 1_Camera_Pointcloud_Alignment/Mid360_SIM/setup_ubuntu/fastlio.rviz \
/root/fastlio_ws/src/FAST_LIO_ROS2/rviz/fastlio.rviz


# ==================================================
# Default container start command
# ==================================================
# Opens an interactive bash shell when the container starts
WORKDIR /root/fastlio_ws
CMD ["/bin/bash"]