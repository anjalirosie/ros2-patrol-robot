# Run the whole demo on any OS with Docker:
#   docker build -t patrol_robot .
#   docker run --rm -it patrol_robot
FROM ros:jazzy-ros-base
WORKDIR /ws
COPY . src/patrol_robot
RUN apt-get update && rosdep update && \
    rosdep install --from-paths src --ignore-src -y && \
    rm -rf /var/lib/apt/lists/*
RUN . /opt/ros/jazzy/setup.sh && colcon build
CMD ["bash", "-c", ". /opt/ros/jazzy/setup.sh && . install/setup.sh && ros2 launch patrol_robot patrol.launch.py"]
