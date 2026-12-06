---
venue: ICRA
year: 2024
repo: adamseew__rb5
url: https://github.com/adamseew/rb5
commit: dd0b27a
paper: "RB5 Low-Cost Explorer: Implementing Autonomous Long-Term Exploration on Low-Cost Robotic Hardware"
languages: C++
ros: ROS 2 Foxy
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/check_path.py, docker/obstacles_driver.py
base_image: ros:foxy-ros-base
gpu_required: "no"
data: synthetic
demo: "hardware-free run of the paper's ROS 2 nodes: dead-reckoning + vector-field path follower closed loop, gap-following obstacles node fed synthetic gap points, motor-command serial output to a socat pseudo-tty"
run_command: docker build --progress=plain -t osrr/adamseew__rb5:demo . && docker run --rm --name osrr_rb5 -e ROS_DOMAIN_ID=71 osrr/adamseew__rb5:demo
result: partial
result_detail: path follower converged from 3.54 m to 0.10 m off line y=x+5 in 60 s (heading 47.1 vs 45 deg); obstacles node 5/5 synthetic gap scenarios gave expected commands; serial "0.5:-0.3 " received on fake Teensy port; no real sensor/SLAM pipeline or hardware
fixes: "use ROS 2 Foxy (Humble build fails: missing sensor_msgs dependency in CMakeLists); create ~/.ros/log before starting nodes in parallel (Foxy spdlog race abort); run node binaries directly instead of ros2 run so SIGINT stops them; socat pty linked at /dev/ttyTHS0 for the Teensy serial link"
image_size: 1.69 GB
build_minutes: 3
work_minutes: 40
date: "2026-12-04"
---

## Summary

The repo is the ROS 2 package `rb5-ground-robot` that runs on the Jetson NX of the RB5 rocker-bogie robot. It has 6 small C++ nodes: a reactive gap-following controller (`obstacles`), a guiding-vector-field path follower (`chw_plan_static`), a dead-reckoning estimator (`pos_estimator`), a serial bridge to the Teensy motor controller (`chw_ctl_comm`), a base-station link over HTTP or LoRa (`chw_bs_comm`) and a gphoto2 camera trigger. The perception side (RealSense D435 + ORB-SLAM3 + point-cloud gap detection) lives in a separate ROS 1 repo, `rb5-ground-navigation`, linked as an SSH submodule. The base station (PHP) is in another submodule. There is no simulator, dataset or test. I built the package in a Foxy container and ran a headless demo that drives four of the six nodes with synthetic inputs. All checks passed. The result is `partial` because the real exploration pipeline (camera → ORB-SLAM3 → pcd_wrapper → bridge → obstacles → robot) and the hardware cannot be run here.

## Repository

- ROS 2 ament_cmake package, C++14, Boost (ublas), message_filters, cv_bridge. About 1.7k lines.
- Submodules `rb5-ground-navigation` (ROS 1 pcd_wrapper/pose_pub plus a ros1_bridge config) and `rb5-base-server` use `git@github.com:` URLs, so they are not checked out. I cloned rb5-ground-navigation over HTTPS into scratch only to read which topics it publishes and what they mean: `ld_point1/2` are the two points with the widest gap along x, and `min_z` is the nearest depth.
- Hardware: Teensy on `/dev/ttyTHS0` (9600 baud), LoRa RN2903 on `/dev/ttyUSB0`, RealSense D435, gphoto2 camera.

## Steps

1. Read the README, CMakeLists, headers and nodes. Found the closed loop `ground_based/cmd` → `pos_estimator` → `ground_based/position|orientation` → `chw_plan_static` → `ground_based/cmd`. It is a self-contained kinematic simulation of the vector-field path follower (line y = x + 5, gain KE = 0.2).
2. The first Dockerfile used `ros:humble-ros-base` and the build failed:
   `chw_bs_comm.hpp:19:10: fatal error: sensor_msgs/msg/compressed_image.hpp: No such file or directory` (in chw_ctl_comm, pos_estimator and chw_plan_static).
   CMakeLists does not declare `sensor_msgs` for those targets. Foxy installed all headers into one flat include directory, so the build worked there. I switched to `ros:foxy-ros-base` (Ubuntu 20.04, matching the Jetson era). The build then passes unmodified, with warnings only. The apt sources in the foxy image still work.
3. Demo script, first run: `set -u` broke `setup.bash` (`AMENT_TRACE_SETUP_FILES: unbound variable`), so I removed it. Next run: `chw_plan_static` aborted with `failed to configure logging: Failed to create log directory: /root/.ros/log` because two nodes raced to create it, and `ros2 run` on Foxy did not pass SIGINT on, so the script hung. Fixed by running `mkdir -p ~/.ros/log` first and starting the binaries directly from `install/.../lib`.
4. Demo parts:
   - A: `pos_estimator` + `chw_plan_static` for 60 s. `check_path.py` reads the estimator's `debug.log` (x, y, heading at 10 Hz) and checks the distance to the line.
   - B: `obstacles` plus `obstacles_driver.py` (rclpy). The driver publishes synthetic ld_point1/ld_point2/min_z/pose for 5 scenarios and compares the emitted `[x, y]` command with the formula from the header constants. ApproximateTime sync on these header-less messages works on Foxy: the stamps default to 0.
   - C: `chw_ctl_comm` (serial mode, as in its main). socat creates a pty pair linked to `/dev/ttyTHS0`, and the script checks the bytes that arrive on the other end.

## Result

```
[demo]   t=  0.0s  x=  0.000 y=  0.000 heading=  90.00  dist_to_path=-3.536
[demo]   t= 19.6s  x=  0.701 y=  3.689 heading=  66.90  dist_to_path=-1.423
[demo]   t= 39.2s  x=  2.722 y=  7.098 heading=  53.70  dist_to_path=-0.442
[demo]   t= 58.8s  x=  5.378 y= 10.224 heading=  47.10  dist_to_path=-0.108
[demo] samples=599 travelled=12.07 m  initial |d|=3.536 m  final |d|=0.100 m  max |d| last 10s=0.215 m  final heading=47.1 deg (path heading 45)
[demo] Part A PASS: robot converged to the path
[demo]   gap straight ahead   ld_x=(-0.30,+0.30) min_z=1.50 -> cmd (0, 63) expected (0, 63) (6 msgs) OK
[demo]   gap to the right     ld_x=(+0.10,+0.50) min_z=1.50 -> cmd (-46, 53) expected (-46, 53) (6 msgs) OK
[demo]   gap to the left      ld_x=(-0.50,-0.10) min_z=1.50 -> cmd (46, 53) expected (46, 53) (6 msgs) OK
[demo]   small offset left    ld_x=(-0.20,+0.10) min_z=1.50 -> cmd (41, 53) expected (41, 53) (6 msgs) OK
[demo]   obstacle too close   ld_x=(-0.30,+0.30) min_z=0.25 -> cmd (0, 0) expected (0, 0) (6 msgs) OK
[demo] Part B PASS
[INFO] [chw_ctl_node]: Transmitted 0.5:-0.3  using serial connection
[demo] serial bytes received by fake Teensy: '0.5:-0.3 0.5:-0.3 0.5:-0.3 '
[demo] Part C PASS
[demo] RESULT: PASS
```

## How to reproduce

```bash
git clone --recurse-submodules -b osrr-replication https://github.com/OpenSourceRoboticsRepos/adamseew__rb5.git
cd adamseew__rb5
docker build --progress=plain -t osrr/adamseew__rb5:demo .
docker run --rm --name osrr_rb5 -e ROS_DOMAIN_ID=71 osrr/adamseew__rb5:demo      # ~2 min
docker run --rm --name osrr_rb5 -e ROS_DOMAIN_ID=71 -e DURATION_A=120 osrr/adamseew__rb5:demo   # longer path run
```

## Limitations / notes

- There is no simulator or recorded data. The paper's long-term exploration experiments (energy, LoRa range, ORB-SLAM3 mapping) cannot be reproduced. Part B shows the controller logic only on hand-made gap points, not on real point clouds. The ROS 1 `rb5-ground-navigation` pcd_wrapper, which needs ORB-SLAM3 and ros1_bridge, was not built.
- `chw_bs_comm` (HTTP base station / LoRa RN2903) and `camera_wrapper` (gphoto2) were built but not run.
- Upstream issues seen while reading the code: the Humble+ build breaks (missing `sensor_msgs` dependency). In `obstacles`, `ctl_count` is a `size_t`, so `--ctl_count <= 0` wraps around after the stale-command warning, and old commands may be published again. `utility_serial_read(data, portname, bitrate)` calls itself forever. `chw_plan_static` uses `atan` rather than `atan2`, so the desired heading is limited to [-90, 90] deg.
- The README's second command `ros2 run rb5-ground-robot chw_bs_bs` is a typo. The node is `chw_ctl_comm`.
