FROM osrf/ros:foxy-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV DISPLAY=:1
ENV LIBGL_ALWAYS_SOFTWARE=1

# Install Gazebo 11 ROS2 integration, Nav2, Python scientific stack, and noVNC virtual desktop
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-foxy-gazebo-ros-pkgs \
    ros-foxy-navigation2 \
    ros-foxy-nav2-bringup \
    ros-foxy-rmw-cyclonedds-cpp \
    ros-foxy-robot-state-publisher \
    ros-foxy-joint-state-publisher \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-scipy \
    python3-matplotlib \
    python3-opencv \
    python3-yaml \
    wireless-tools \
    iw \
    xvfb \
    x11vnc \
    fluxbox \
    novnc \
    websockify \
    scrot \
    xterm \
    && rm -rf /var/lib/apt/lists/*

# Create ROS 2 workspace and copy our LIMO PRO packages
WORKDIR /ros2_ws
COPY limo_wifi_heatmap_interfaces /ros2_ws/src/limo_wifi_heatmap_interfaces
COPY limo_wifi_heatmap /ros2_ws/src/limo_wifi_heatmap
COPY limo_gazebo_sim /ros2_ws/src/limo_gazebo_sim

RUN /bin/bash -c "source /opt/ros/foxy/setup.bash && colcon build --symlink-install"

COPY gazebo-sim/start_desktop.sh /start_desktop.sh
RUN chmod +x /start_desktop.sh

RUN echo "source /opt/ros/foxy/setup.bash" >> /root/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> /root/.bashrc

EXPOSE 6080

CMD ["/start_desktop.sh"]
