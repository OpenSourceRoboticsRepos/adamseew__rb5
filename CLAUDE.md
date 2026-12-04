# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

`rb5-ground-robot`: the ROS 2 (ament_cmake, C++14) package that runs on the Jetson NX companion computer of the RB5 low-cost rocker-bogie explorer (ICRA 2024, "RB5 Low-Cost Explorer: Implementing Autonomous Long-Term Exploration on Low-Cost Robotic Hardware"). Two companion repos are git submodules with SSH URLs (not checked out here):

- `rb5-ground-navigation` (ROS 1): `pcd_wrapper` takes the ORB-SLAM3 / RealSense D435 point cloud, finds the widest gap along x and publishes `/pointcloud_depth_wrapper/{ld_point1,ld_point2}` (`geometry_msgs/Point`) and `/pointcloud_depth_wrapper/min_z` (`std_msgs/Float32`); bridged to ROS 2 with `ros1_bridge` (`bridge.yaml`).
- `rb5-base-server`: PHP/JS web base station for remote human intervention.

## Nodes (`src/`, headers with all constants in `include/`)

All nodes are in namespace `ytcg`, single-file `rclcpp::Node` subclasses, plus `src/utility.cpp` (serial-port helpers: `/dev/ttyTHS0` write @9600, `/dev/ttyUSB0` read @57600; shell exec).

| executable | role | in | out |
|-|-|-|-|
| `obstacles` | reactive gap-following controller (the exploration behaviour) | ld_point1/2, min_z (ApproximateTime sync), `/orb_slam3_ros_wrapper/pose` | `ground_based/cmd` (Int8MultiArray `[turn x, speed y]`, -100..100) every 500 ms |
| `chw_plan_static` | guiding-vector-field path follower (line `y=x+5`, or circle) | `ground_based/position`, `ground_based/orientation` | `ground_based/cmd` |
| `pos_estimator` | dead-reckoning from commands (`MAX_VEL` 0.216 m/s, `MAX_ANG_VEL`), 10 Hz; writes `debug.log` (x,y,heading) in cwd | `ground_based/cmd` | position, orientation |
| `chw_ctl_comm` | forwards cmd to the Teensy as `"x/100:y/100 "` (serial; ethernet mode writes to file `$CHW_CTL_DIR`) | `ground_based/cmd` | serial `/dev/ttyTHS0` |
| `chw_bs_comm` | base-station link: HTTP polling of `$BS_ADDR:$BS_PORT` (802.11) or LoRa RN2903 on `/dev/ttyUSB0`; image upload | `image_raw/compressed` | `ground_based/cmd` |
| `camera_wrapper` | periodic `gphoto2` capture | – | jpg files |

Tunables of `obstacles` are ROS parameters (`init_velocity`, `turning_ratio_x/y`, `min/max_turning_rate`); everything else is `#define`s in the headers.

## Build

```bash
# inside a ROS 2 Foxy workspace src/
colcon build --packages-select rb5-ground-robot
ros2 run rb5-ground-robot obstacles
```

Needs Foxy (or a flat include layout): on Humble+ `chw_ctl_comm`, `chw_plan_static`, `pos_estimator` include `chw_bs_comm.hpp` → `sensor_msgs/msg/compressed_image.hpp`, but CMakeLists does not list `sensor_msgs` for them, so the build fails.

## Docker (replication)

```bash
docker build --progress=plain -t osrr/adamseew__rb5:demo .
docker run --rm --name osrr_rb5 -e ROS_DOMAIN_ID=71 osrr/adamseew__rb5:demo
```

`Dockerfile` (ros:foxy-ros-base, colcon build in `/ws`) runs `docker/run_demo.sh`, a hardware-free demo in three parts:

- A: `pos_estimator` + `chw_plan_static` in closed loop for `DURATION_A` s (default 60); `docker/check_path.py` reads `debug.log` and checks convergence to the line `y=x+5` from (0,0).
- B: `obstacles` fed synthetic gap points by `docker/obstacles_driver.py`; emitted commands are compared with the header formula.
- C: `chw_ctl_comm` writes to a `socat` pseudo-tty linked at `/dev/ttyTHS0`; checks the bytes `0.5:-0.3 `.

Prints `[demo] RESULT: PASS|FAIL`. `chw_bs_comm` and `camera_wrapper` are not exercised (need base-station server / LoRa radio / gphoto2 camera).
