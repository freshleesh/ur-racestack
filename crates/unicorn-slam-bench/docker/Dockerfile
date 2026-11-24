# unicorn-slam-baseline:jazzy — measured baselines for unicorn-slam.
#  * Cartographer + cartographer_ros built from the stack's vendored source (copied into the
#    build context by build_baseline.sh; the stack checkout is never modified).
#  * slam_toolbox from the jazzy apt package.
# Build: crates/unicorn-slam-bench/docker/build_baseline.sh
FROM ros:jazzy-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build git python3-colcon-common-extensions python3-rosdep \
      libabsl-dev libcairo2-dev libceres-dev libgflags-dev libgoogle-glog-dev liblua5.2-dev lua5.2 \
      libprotobuf-dev protobuf-compiler libboost-iostreams-dev libeigen3-dev libgmock-dev libgtest-dev \
      libpcl-dev ros-jazzy-pcl-conversions ros-jazzy-tf2-eigen ros-jazzy-urdf ros-jazzy-rosbag2-cpp \
      ros-jazzy-rosbag2-storage ros-jazzy-rosbag2-py ros-jazzy-rosbag2-storage-default-plugins \
      ros-jazzy-robot-state-publisher ros-jazzy-visualization-msgs ros-jazzy-tf2-ros ros-jazzy-tf2-msgs \
      ros-jazzy-slam-toolbox python3-numpy \
    && rm -rf /var/lib/apt/lists/*
COPY src /ws/src
WORKDIR /ws
# At most 8 compile jobs (other benchmarks share the host).
RUN . /opt/ros/jazzy/setup.sh && CMAKE_BUILD_PARALLEL_LEVEL=8 MAKEFLAGS=-j8 colcon build \
      --executor sequential --packages-select cartographer cartographer_ros_msgs cartographer_ros \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      --event-handlers console_direct- && rm -rf build log
RUN echo ". /opt/ros/jazzy/setup.sh; . /ws/install/setup.sh" > /etc/profile.d/ws.sh
