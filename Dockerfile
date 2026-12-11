FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONDONTWRITEBYTECODE=1

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        python3-serial \
        mpg123 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src /ws/src

RUN . /opt/ros/jazzy/setup.sh \
    && colcon build --symlink-install --packages-select ugv_rover_bridge

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "ugv_rover_bridge", "bridge.launch.py"]
