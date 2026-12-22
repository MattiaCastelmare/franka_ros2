#!/bin/bash
# Hand-eye calibration of the FR3's fixed D455 (AprilTag on the Franka Hand): the KUKA's scripts/calib_d455.sh (11/12/2026).
#   ./scripts/calib_d455.sh                       25 poses, all the joints
#   ./scripts/calib_d455.sh num_samples:=30 max_speed:=0.2
#   ./scripts/calib_d455.sh joint_ranges:='[0.30, 0.15, 0.15, 0.20, 0.60, 0.0, 0.0]'   wrist and flange still (tag badly fixed)
#   ROBOT_IP=... ./scripts/calib_d455.sh          another address of the robot
# Before: FCI on, the robot by hand in a pose where the D455 sees the tag well, the flange well over 30 cm from the table (the poses
# are drawn around it; none goes under min_flange_z_m).
# It stops a lab run left alive (one driver at a time), runs handeye_calibration.launch.py in franka_ros2 and,
# if the test error is under 10 mm, the launch writes config/camera_extrinsics.yaml (the old one is kept here as .bak).
set -e
[ -f "$(dirname "$0")/pc_local.sh" ] && . "$(dirname "$0")/pc_local.sh"   # this PC's container, robot address ... (not in git)
C=${FR3_CONTAINER:-franka_ros2}
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(dirname "$HERE")
EXT=$REPO/franka_thales_experiments/config/camera_extrinsics.yaml
command -v docker > /dev/null || { echo "run this on the HOST"; exit 1; }
docker ps --format '{{.Names}}' | grep -qx "$C" || { echo "container $C not running"; exit 1; }

echo "== stopping a lab run, if any"
"$HERE/franka_voice.sh" --stop > /dev/null 2>&1 || true
sleep 2

ARGS=("$@")
[ -n "$ROBOT_IP" ] && ARGS+=("robot_ip:=$ROBOT_IP")
[ -n "$LOAD_GRIPPER" ] && ARGS+=("load_gripper:=$LOAD_GRIPPER")
cp "$EXT" "$EXT.bak"
echo "== calibration: ${ARGS[*]}"
echo "   (old extrinsics saved as $(basename "$EXT").bak)"
xhost +local:docker > /dev/null 2>&1 || true
QA=$(printf "'%s' " "${ARGS[@]}")
TT=-i; [ -t 0 ] && TT=-it
docker exec $TT -e DISPLAY="${DISPLAY:-:0}" $C bash -lc \
  "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && \
   ros2 launch franka_thales_experiments handeye_calibration.launch.py $QA" || true

echo
if cmp -s "$EXT" "$EXT.bak"; then
  echo "== camera_extrinsics.yaml NOT changed (calibration not saved: see the error above)"
  # 30/11 (joints 5-6 still, the tag ~1.8 m away: the rotation-based hand-eye fails): the same poses solved from the tag positions only
  DS=$(ls -t "$REPO"/experiment_logs/handeye/handeye_*.yaml 2>/dev/null | head -1)
  if [ -n "$DS" ]; then
    echo "== the same poses from the tag positions only (scripts/calib/handeye_positions.py):"
    python3 "$HERE/calib/handeye_positions.py" "$DS" || true
    echo "   to write it (only if its test is under 10 mm):  python3 $HERE/calib/handeye_positions.py $DS --apply"
  fi
else
  echo "== camera_extrinsics.yaml updated. Old -> new:"
  diff <(grep -A3 -E '^(translation|rotation):' "$EXT.bak") <(grep -A3 -E '^(translation|rotation):' "$EXT") || true
  echo "   Back to the old one:  cp $EXT.bak $EXT"
  echo "   It is used from the next ./scripts/franka_voice.sh"
fi
