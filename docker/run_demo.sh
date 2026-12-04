#!/bin/bash
# Headless demo of the rb5-ground-robot ROS 2 nodes with synthetic inputs (no robot hardware).

source /opt/ros/${ROS_DISTRO}/setup.bash
source /ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-71}
export RCUTILS_LOGGING_BUFFERED_STREAM=1
DURATION_A=${DURATION_A:-60}
OUT=/tmp/rb5_demo; mkdir -p $OUT; cd $OUT
BIN=/ws/install/rb5-ground-robot/lib/rb5-ground-robot   # run binaries directly so SIGINT reaches them
mkdir -p ~/.ros/log   # avoid a race when several nodes create it at once (Foxy rcl_logging_spdlog aborts)
rc=0

echo "[demo] ===== Part A: closed loop pos_estimator + chw_plan_static (vector field, path y = x + 5) for ${DURATION_A}s ====="
rm -f debug.log
$BIN/pos_estimator   > A_pos.log  2>&1 & P1=$!
$BIN/chw_plan_static > A_plan.log 2>&1 & P2=$!
sleep $DURATION_A
kill -INT $P1 $P2; wait $P1 $P2 2>/dev/null
grep -m3 "Publishing the control" A_plan.log
python3 /ws/docker/check_path.py debug.log || rc=1

echo "[demo] ===== Part B: obstacles (gap-following reactive controller) with synthetic gap points ====="
$BIN/obstacles > B_obst.log 2>&1 & P3=$!
python3 /ws/docker/obstacles_driver.py || rc=1
kill -INT $P3; wait $P3 2>/dev/null
grep -E "detected midpoint|too close|first p" B_obst.log | head -6

echo "[demo] ===== Part C: chw_ctl_comm -> serial (socat pseudo-tty in place of /dev/ttyTHS0) ====="
socat pty,raw,echo=0,link=/dev/ttyTHS0 pty,raw,echo=0,link=/tmp/teensy > C_socat.log 2>&1 & S=$!
sleep 1
( timeout 8 cat /tmp/teensy > C_serial.txt ) & R=$!
$BIN/chw_ctl_comm > C_ctl.log 2>&1 & P4=$!
sleep 2
ros2 topic pub --times 3 -r 2 /ground_based/cmd std_msgs/msg/Int8MultiArray "{data: [50, -30]}" > /dev/null
sleep 1
kill -INT $P4; wait $P4 2>/dev/null; wait $R; kill $S 2>/dev/null
grep -m1 Transmitted C_ctl.log
echo "[demo] serial bytes received by fake Teensy: '$(cat C_serial.txt)'"
if grep -q "0.5:-0.3 " C_serial.txt; then echo "[demo] Part C PASS"; else echo "[demo] Part C FAIL"; rc=1; fi

if [ $rc -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $rc
