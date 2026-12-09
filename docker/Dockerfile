FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y \
    ros-jazzy-mavros \
    build-essential \
    clang-format \
    cmake \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && \
    ros2 run mavros install_geographiclib_datasets.sh"

WORKDIR /workspace/ucds

CMD ["bash"]
