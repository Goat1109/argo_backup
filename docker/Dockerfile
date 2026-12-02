FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

# 1. 필수 시스템, 빌드 도구 및 ROS 2 라이브러리 설치
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    pkg-config \
    git \
    wget \
    curl \
    nano \
    python3-pip \
    python3-colcon-common-extensions \
    libpcl-dev \
    libopencv-dev \
    libyaml-cpp-dev \
    libgoogle-glog-dev \
    libtbb-dev \
    libgflags-dev \
    libusb-1.0-0-dev \
    udev \
    libpcap-dev \
    libprotobuf-dev \
    protobuf-compiler \
    libgrpc++-dev \
    protobuf-compiler-grpc \
    libdraco-dev \
    ffmpeg \
    net-tools \
    iputils-ping \
    ros-humble-pcl-ros \
    ros-humble-pcl-conversions \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-rviz2 \
    ros-humble-tf2-geometry-msgs \
    ros-humble-eigen3-cmake-module \
    && rm -rf /var/lib/apt/lists/*

# Runtime dependencies for the ROS-to-FC MAVLink bridge (colcon does not install these).
RUN python3 -m pip install --no-cache-dir \
    'pymavlink==2.4.50' 'pyserial>=3.5,<4' 'PyYAML>=5.4,<7'

# 2. Livox-SDK2 설치 (Mid-360 라이다 통신용 필수 C++ SDK)
WORKDIR /root/thirdparty
RUN git clone https://github.com/Livox-SDK/Livox-SDK2.git && \
    cd Livox-SDK2 && \
    mkdir build && cd build && \
    cmake .. && \
    make -j$(nproc) && \
    make install && \
    cd /root/thirdparty && rm -rf Livox-SDK2

# 3. 워크스페이스 환경 설정 및 bashrc 구성
WORKDIR /root/argo_ws
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "if [ -f /root/argo_ws/install/setup.bash ]; then source /root/argo_ws/install/setup.bash; fi" >> /root/.bashrc

COPY entrypoint.sh /root/entrypoint.sh
RUN chmod +x /root/entrypoint.sh

ENTRYPOINT ["/root/entrypoint.sh"]
CMD ["/bin/bash"]

# Web bag recorder (container shell).
RUN echo "alias bag_epic='/root/argo_ws/scripts/run_bag.sh epic'" >> /root/.bashrc
RUN echo "alias zweb='/root/argo_ws/scripts/run_web_remote.sh'" >> /root/.bashrc

# Offboard test aliases: preview by default; no FC commands without explicit opt-in.
RUN echo "alias go_front='ros2 launch zav_real_control offboard_test.launch.py test:=go_front'" >> /root/.bashrc
RUN echo "alias go_right='ros2 launch zav_real_control offboard_test.launch.py test:=go_right'" >> /root/.bashrc
RUN echo "alias go_back='ros2 launch zav_real_control offboard_test.launch.py test:=go_back'" >> /root/.bashrc
RUN echo "alias go_left='ros2 launch zav_real_control offboard_test.launch.py test:=go_left'" >> /root/.bashrc
RUN echo "alias waypoint_square='ros2 launch zav_real_control offboard_test.launch.py test:=waypoint_square'" >> /root/.bashrc
RUN echo "alias waypoint_circle='ros2 launch zav_real_control offboard_test.launch.py test:=waypoint_circle'" >> /root/.bashrc
