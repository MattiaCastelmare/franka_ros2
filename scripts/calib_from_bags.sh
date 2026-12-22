#!/bin/bash
# FR3 copy of the KUKA's scripts/calib_from_bags.sh (11/12/2026).
# 25/11/2026 (the user: "the tool changes place every time"): the D455 moves between sessions; its extrinsic refined from the RECORDED runs,
# no tag needed: the robot model (URDF meshes at the recorded joints) aligned to the D455 depth over the still poses (robust ICP), fit on
# half the runs of the day and checked on the other half. Needs runs recorded with REC_IMAGES=1 ./scripts/franka_voice.sh (experiment_logs/franka_voice_<day>_*).
#   ./scripts/calib_from_bags.sh 20261125            fit and report (nothing written)
#   ./scripts/calib_from_bags.sh 20261125 --apply    and write config/camera_extrinsics.yaml (git keeps the old one)
# KUKA, 25/11: 83 poses of 7 runs, model-to-depth distance 29.7 -> 11.6 mm on the poses not used for the fit; draw_check.py draws old / new.
set -e
HERE=$(cd "$(dirname "$0")" && pwd); DAY=$1
[ -n "$DAY" ] || { echo "usage: $0 <yyyymmdd> [--apply]"; exit 1; }
[ -f "$(dirname "$0")/pc_local.sh" ] && . "$(dirname "$0")/pc_local.sh"   # this PC's container, robot address ... (not in git)
C=${FR3_CONTAINER:-franka_ros2}; R="source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && cd /tmp"; S=/ros2_ws/src/scripts/calib
RUNS=$(ls "$HERE/../experiment_logs" | grep "^franka_voice_${DAY}_" | tr "\n" " ") || true
[ -n "$RUNS" ] || { echo "no run of $DAY in experiment_logs (franka_voice_${DAY}_*)"; exit 1; }
mkdir -p "$HERE/../experiment_logs/calib_frames"
nice -n 10 python3 "$HERE/calib/extract_frames.py" $RUNS      # on the host: zstd is not in the container
docker exec $C bash -c "$R && nice -n 10 python3 $S/fit_extrinsics.py $DAY"
# 30/11 (the user: "does the script show me the calibration image too?"): the robot model drawn on the D455 images with the calibration
# in use (red) and the new one (green), saved and opened
docker exec $C bash -c "$R && python3 $S/draw_check.py $DAY" || true
IMG="$HERE/../experiment_logs/calib_frames/vis/grid_$DAY.jpg"; echo "check image: $IMG (red = calibration in use, green = new)"
[ -n "$DISPLAY" ] && [ -f "$IMG" ] && (xdg-open "$IMG" > /dev/null 2>&1 &)
if [ "$2" = --apply ]; then
  python3 - "$HERE/../experiment_logs/calib_frames/fit_$DAY.json" "$HERE/../franka_thales_experiments/config/camera_extrinsics.yaml" "$DAY" <<'PY'
import json, sys
f = json.load(open(sys.argv[1])); t, q = f['t'], f['q']
if not f['test_mm'] < f['test_old_mm']: sys.exit(f"NOT written: on the test poses {f['test_old_mm']:.1f} -> {f['test_mm']:.1f} mm, no better")
open(sys.argv[2], 'w').write(f"""# D455 refined from the runs of {sys.argv[3]} (scripts/calib_from_bags.sh): correction {f['dt_cm']:.1f} cm / {f['dR_deg']:.1f} deg
parent_frame: base
child_frame: camera_color_optical_frame
translation:
  x: {t[0]:.6f}
  y: {t[1]:.6f}
  z: {t[2]:.6f}
rotation:
  x: {q[0]:.6f}
  y: {q[1]:.6f}
  z: {q[2]:.6f}
  w: {q[3]:.6f}
""")
print('written', sys.argv[2])
PY
fi
