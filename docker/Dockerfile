FROM ros:jazzy-ros-base

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-ur \
      nlohmann-json3-dev \
      iputils-ping netcat-openbsd \
 && rm -rf /var/lib/apt/lists/*

# Source ROS automatically in interactive shells (docker compose exec ... bash)
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

WORKDIR /ros
