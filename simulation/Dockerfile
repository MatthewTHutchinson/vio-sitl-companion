# Headless Gazebo development runtime. No ROS installation is required.
# Source and experiment output are mounted from the SSD at runtime.
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates curl gnupg build-essential cmake git pkg-config \
    python3 python3-venv libopencv-dev rapidjson-dev libgl1-mesa-dri \
    mesa-utils xvfb xauth && rm -rf /var/lib/apt/lists/*
# Official Gazebo Harmonic package repository; signed packages for this arch.
RUN curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
      -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg && \
    echo "deb [signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" \
      > /etc/apt/sources.list.d/gazebo-stable.list && \
    apt-get update && apt-get install -y --no-install-recommends gz-harmonic && \
    rm -rf /var/lib/apt/lists/*
ENV LIBGL_ALWAYS_SOFTWARE=1
WORKDIR /workspace
