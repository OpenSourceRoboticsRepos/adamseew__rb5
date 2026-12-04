# RB5 Low-Cost Explorer (ICRA 2024) -- rb5-ground-robot ROS 2 package, headless replication image.
#
# The real system runs on a Jetson NX with a RealSense D435 + ORB-SLAM3 (ROS 1, bridged), a Teensy
# motor controller on /dev/ttyTHS0 and a LoRa RN2903 on /dev/ttyUSB0. None of that hardware exists
# here, so the demo drives the paper's ROS 2 nodes with synthetic inputs:
#   A) closed loop pos_estimator (dead reckoning) <-> chw_plan_static (guiding vector field, line y=x+5)
#   B) obstacles (gap-following reactive controller) fed synthetic ld_point1/ld_point2/min_z/pose
#   C) chw_ctl_comm writing the motor command to a socat pseudo-terminal standing in for /dev/ttyTHS0
#
# Build:   docker build --progress=plain -t osrr/adamseew__rb5:demo .
# Run:     docker run --rm --name osrr_rb5 -e ROS_DOMAIN_ID=71 osrr/adamseew__rb5:demo
#          (prints per-part checks and a final "[demo] RESULT: PASS|FAIL")
# Shell:   docker run --rm -it --name osrr_rb5 -e ROS_DOMAIN_ID=71 osrr/adamseew__rb5:demo bash
#          ros2 run rb5-ground-robot pos_estimator   # etc.

# Foxy (Ubuntu 20.04, the Jetson NX era) is required: on Humble the upstream CMakeLists misses the
# sensor_msgs dependency of chw_ctl_comm/chw_plan_static/pos_estimator (headers no longer in a flat include dir).
ARG ROS_DISTRO=foxy
FROM ros:${ROS_DISTRO}-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake python3-colcon-common-extensions \
        libboost-system-dev libboost-filesystem-dev libboost-regex-dev \
        ros-${ROS_DISTRO}-cv-bridge ros-${ROS_DISTRO}-message-filters \
        ros-${ROS_DISTRO}-geometry-msgs ros-${ROS_DISTRO}-nav-msgs ros-${ROS_DISTRO}-sensor-msgs \
        socat \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY CMakeLists.txt package.xml /ws/src/rb5/
COPY include /ws/src/rb5/include
COPY src /ws/src/rb5/src
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF --event-handlers console_direct+

COPY docker /ws/docker
RUN chmod +x /ws/docker/*.sh
ENV ROS_DISTRO=${ROS_DISTRO}
CMD ["/ws/docker/run_demo.sh"]
