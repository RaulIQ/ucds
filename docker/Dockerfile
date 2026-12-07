FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y \
    build-essential \
    clang-format \
    cmake \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace/ucds

CMD ["bash"]
