# Camera recorder for the NUC car (unicorn3): OAK-D Pro (depthai 2.x) + ZED 2 (zed-open-capture, no ZED SDK / GPU).
# Built on the car's own ROS 2 image so the DDS setup matches; the car image itself is not changed.
FROM unicorn-car:jazzy
USER root
RUN apt-get update && apt-get install -y --no-install-recommends python3-opencv python3-pip libusb-1.0-0-dev \
      libhidapi-dev git g++ ros-jazzy-rosbag2-storage-mcap && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir --break-system-packages --no-deps "depthai==2.34.0.0" \
 && python3 -c "import depthai, numpy; print('depthai', depthai.__version__, 'numpy', numpy.__version__)"
# zed-open-capture (MIT, Stereolabs): compiled straight into zedcap, no CMake install
COPY zedcap.cpp /opt/zedcap/
# pinned to the commit in the image used on the car (2026-12-01)
ARG ZED_OPEN_CAPTURE_REF=dde69eecbebf
RUN git clone -q https://github.com/stereolabs/zed-open-capture /opt/zed-open-capture \
 && cd /opt/zed-open-capture && git checkout -q ${ZED_OPEN_CAPTURE_REF} && git rev-parse HEAD > /opt/zedcap/zed-open-capture.commit \
 && g++ -O2 -std=c++17 -DVIDEO_MOD_AVAILABLE -DSENSORS_MOD_AVAILABLE -Iinclude -I/usr/include/hidapi \
      src/videocapture.cpp src/sensorcapture.cpp /opt/zedcap/zedcap.cpp -o /opt/zedcap/zedcap \
      -lusb-1.0 -lhidapi-libusb -lpthread
