FROM ros:humble-ros-base

RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-serial \
    can-utils \
    ros-humble-dynamixel-sdk \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install python-can

WORKDIR /ros2_ws
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
    && echo "[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash" >> /root/.bashrc
