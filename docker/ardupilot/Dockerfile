FROM ubuntu:22.04

ARG ARDUPILOT_VERSION=Copter-4.6.3
ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    git \
    sudo \
    ca-certificates \
    lsb-release \
    tzdata \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m -s /bin/bash ardupilot \
    && echo "ardupilot ALL=(ALL) NOPASSWD:ALL" \
        > /etc/sudoers.d/ardupilot \
    && chmod 0440 /etc/sudoers.d/ardupilot

USER ardupilot

WORKDIR /home/ardupilot

RUN git clone \
    --branch ${ARDUPILOT_VERSION} \
    --depth 1 \
    --recurse-submodules \
    https://github.com/ArduPilot/ardupilot.git

WORKDIR /home/ardupilot/ardupilot

RUN DO_AP_STM_ENV=0 \
    SKIP_AP_GRAPHIC_ENV=1 \
    SKIP_AP_COV_ENV=1 \
    SKIP_AP_EXT_ENV=1 \
    SKIP_AP_GIT_CHECK=1 \
    AP_DOCKER_BUILD=1 \
    USER=ardupilot \
    Tools/environment_install/install-prereqs-ubuntu.sh -y

ENV PATH="/home/ardupilot/.local/bin:${PATH}"

RUN ./waf configure --board sitl \
    && ./waf copter

CMD ["bash"]
