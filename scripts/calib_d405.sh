#!/bin/bash
# Hand-eye calibration of the FR3's wrist D405 (camera on the flange, AprilTag fixed on the table), in one command as
# scripts/calib_d455.sh (22/12/2026). Starts the robot driver (trajectory controller), runs handeye_d405.launch.py,
# stops the driver; if the test error is under 10 mm the launch writes config/d405_extrinsics.yaml (the old one kept as .bak).
#   ./scripts/calib_d405.sh                                   20 poses
#   ./scripts/calib_d405.sh tag_id:=95 tag_size:=0.123        the lab board (measured 22/12: a wrong size gives a wrong pose)
#   ./scripts/calib_d405.sh offset_m:=0.08 roll_deg:=15.0 max_speed:=0.15   gentler (camera not firmly fixed)
#   ROBOT_IP=192.168.2.10 LOAD_GRIPPER=false ./scripts/calib_d405.sh       robot address, no Franka Hand mounted
# Before: FCI on, the tag flat on the table, the robot by hand over it with the D405 looking at it from 20-50 cm and the
# flange at least 25 cm over the table (the poses stay within 10 cm of the start, inside a 20 cm sphere).
set -e
[ -f "$(dirname "$0")/pc_local.sh" ] && . "$(dirname "$0")/pc_local.sh"   # this PC's container, robot address ... (not in git)
C=${FR3_CONTAINER:-franka_ros2}
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(dirname "$HERE")
EXT=$REPO/franka_thales_experiments/config/d405_extrinsics.yaml
ROBOT_IP=${ROBOT_IP:-192.168.1.10}
LOAD_GRIPPER=${LOAD_GRIPPER:-true}
command -v docker > /dev/null || { echo "run this on the HOST"; exit 1; }
docker ps --format '{{.Names}}' | grep -qx "$C" || { echo "container $C not running"; exit 1; }
R="source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash"

echo "== stopping a lab run, if any"
FR3_CONTAINER=$C "$HERE/franka_voice.sh" --stop > /dev/null 2>&1 || true
sleep 2

stop_driver() {
  docker exec $C bash -c "pkill -INT -f '[f]r3_robot.launch.py'; sleep 3; pkill -9 -f '[f]r3_robot.launch.py|[r]os2_control_node'; true" \
    > /dev/null 2>&1
}
trap stop_driver EXIT

echo "== robot driver ($ROBOT_IP, load_gripper $LOAD_GRIPPER), log in /tmp/calib_d405_driver.log in the container"
docker exec -d $C bash -c "$R && ros2 launch franka_thales_experiments fr3_robot.launch.py robot_ip:=$ROBOT_IP \
  load_gripper:=$LOAD_GRIPPER controller:=trajectory > /tmp/calib_d405_driver.log 2>&1"
for i in $(seq 60); do
  sleep 1
  docker exec $C bash -c "grep -q 'activated.*joint_trajectory_controller' /tmp/calib_d405_driver.log" 2>/dev/null && break
  if docker exec $C bash -c "grep -qE 'FATAL|process has died' /tmp/calib_d405_driver.log" 2>/dev/null; then
    echo "== the driver did not start:"; docker exec $C bash -c "grep -E 'FATAL|ERROR' /tmp/calib_d405_driver.log | head -5"
    exit 1
  fi
  [ "$i" = 60 ] && { echo "== the driver is not ready after 60 s (FCI on in Desk? robot address?)"; exit 1; }
done
echo "   driver ready"

[ -f "$EXT" ] && cp "$EXT" "$EXT.bak"
echo "== calibration: $*"
xhost +local:docker > /dev/null 2>&1 || true
QA=$(printf "'%s' " "$@")
TT=-i; [ -t 0 ] && TT=-it
docker exec $TT -e DISPLAY="${DISPLAY:-:0}" $C bash -lc "$R && ros2 launch franka_thales_experiments handeye_d405.launch.py $QA" || true

echo
if [ -f "$EXT.bak" ] && cmp -s "$EXT" "$EXT.bak"; then
  echo "== d405_extrinsics.yaml NOT changed (calibration not saved: see the error above)"
  DS=$(ls -t "$REPO"/experiment_logs/handeye/handeye_d405_*.yaml 2>/dev/null | head -1)
  [ -n "$DS" ] && echo "   raw dataset: $DS (solve it again: handeye_d405.launch.py dataset:=/ros2_ws/src/${DS#$REPO/})"
else
  echo "== d405_extrinsics.yaml updated. Old -> new:"
  [ -f "$EXT.bak" ] && diff "$EXT.bak" "$EXT" || true
  echo "   Back to the old one:  cp $EXT.bak $EXT"
fi
