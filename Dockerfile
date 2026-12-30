# Kinematic-ICP (ICRA 2025): build of the ROS 2 package and an offline demo on the authors' sample bag.
#
#   docker build -t kinematic-icp .
#   mkdir -p data results
#   docker run --rm --init --user "$(id -u):$(id -g)" \
#     -v "$PWD/data:/data" -v "$PWD/results:/results" kinematic-icp
#
# The first run downloads the sample bag (780 MB) from the authors' server. CPU only, no display.
# The demo takes about 20 minutes on two cores. The authors' files are not changed in the image.
# With --build-arg APPLY_FIXES=1 docker/suggested_fixes.patch is applied (scan deskewing in the ROS node).
FROM ros:jazzy-ros-base

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
       ca-certificates curl libeigen3-dev libtbb-dev robin-map-dev python3-numpy python3-pip python3-scipy \
       ros-jazzy-sophus ros-jazzy-laser-geometry ros-jazzy-visualization-msgs ros-jazzy-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY cpp src/kinematic-icp/cpp
COPY ros src/kinematic-icp/ros
COPY docker/suggested_fixes.patch /opt/demo/
ARG APPLY_FIXES=0
RUN if [ "$APPLY_FIXES" = 1 ]; then git -C src/kinematic-icp apply /opt/demo/suggested_fixes.patch; fi
RUN . /opt/ros/jazzy/setup.sh \
    && MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --parallel-workers 1 --event-handlers console_direct+

COPY docker/tools src/tools
RUN . /opt/ros/jazzy/setup.sh \
    && cmake -S src/tools -B build/tools -DCMAKE_BUILD_TYPE=Release -DKINEMATIC_ICP_DIR=/ws/src/kinematic-icp/cpp/kinematic_icp \
    && cmake --build build/tools -j2 \
    && cp build/tools/compare_odometry /usr/local/bin/

RUN pip install --no-cache-dir --break-system-packages --no-deps small_gicp==1.0.0

COPY docker/*.sh docker/*.py /opt/demo/
RUN mkdir -p /data /results && chown ubuntu:ubuntu /data /results
ENV HOME=/tmp ROS_LOG_DIR=/tmp/ros_log PYTHONUNBUFFERED=1
USER ubuntu
CMD ["bash", "/opt/demo/run_demo.sh"]
