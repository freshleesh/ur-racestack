# ROS 2 Jazzy with Rust, for building the r2r node layer. ROS is not installed on the host.
FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      clang libclang-dev curl build-essential \
      ros-jazzy-ackermann-msgs ros-jazzy-nav-msgs ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs \
      ros-jazzy-visualization-msgs ros-jazzy-tf2-msgs ros-jazzy-rmw-cyclonedds-cpp \
      ros-jazzy-ros2launch ros-jazzy-tf2-ros-py \
      python3-numpy python3-scipy python3-yaml python3-pil python3-pip \
    && rm -rf /var/lib/apt/lists/*
# Toolchain under /opt so the container can run as the host user and leave no root-owned files.
# racestack's DDS is CycloneDDS (docs/DDS.md); every ros2 process in this image and the images built on it
# (the car image) uses it unless RMW_IMPLEMENTATION is set otherwise. The car's loopback-only CYCLONEDDS_URI
# is set by the car scripts, not here (a laptop must not get it).
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV RUSTUP_HOME=/opt/rustup CARGO_HOME=/opt/cargo
RUN curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain stable --no-modify-path \
    && chmod -R a+rX /opt/rustup /opt/cargo
ENV PATH=/opt/cargo/bin:$PATH
