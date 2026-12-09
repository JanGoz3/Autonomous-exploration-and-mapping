FROM osrf/ros:jazzy-desktop

SHELL ["/bin/bash", "-c"]

# Install RTAB-Map, EKF localization, Nav2 interfaces for explore_lite, TF2 tools, and build tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    python3-colcon-common-extensions \
    ros-jazzy-nav2-costmap-2d \
    ros-jazzy-nav2-msgs \
    ros-jazzy-robot-localization \
    ros-jazzy-rtabmap-ros \
    ros-jazzy-tf2-tools \
    && rm -rf /var/lib/apt/lists/*

# Clone and build Unity's ROS-TCP-Endpoint (ROS 2 branch)
WORKDIR /home/dev_ws
RUN mkdir -p src && \
    git clone -b main-ros2 https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git src/ros_tcp_endpoint && \
    source /opt/ros/jazzy/setup.bash && \
    colcon build

# Clone and build explore_lite in explore_ws (main branch)
RUN mkdir -p /home/dev_ws/explore_ws/src && \
    git clone -b main https://github.com/robo-friends/m-explore-ros2.git /home/dev_ws/explore_ws/src/m-explore-ros2 && \
    cd /home/dev_ws/explore_ws && \
    source /opt/ros/jazzy/setup.bash && \
    colcon build --packages-select explore_lite

COPY sim_files/ /home/dev_ws/
RUN chmod +x /home/dev_ws/imu_bias_calibrator.py /home/dev_ws/explore_goal_bridge.py /home/dev_ws/wheel_slip_gate.py

# Auto-source ROS 2 and workspaces in every new terminal
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "source /home/dev_ws/install/setup.bash" >> /root/.bashrc && \
    echo "source /home/dev_ws/explore_ws/install/setup.bash" >> /root/.bashrc

CMD ["bash"]