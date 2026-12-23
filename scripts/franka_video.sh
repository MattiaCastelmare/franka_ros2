#!/bin/bash
# 23/12/2026 (the user: demo videos of the gesture, the inspection and the "no" on the real FR3): franka_voice.sh without the D405, so
# with the flange (joint 7) free, plus the D455 colour and the whole audio of the microphone; at the end (Ctrl-C) one MP4 of the run.
#   ./scripts/franka_video.sh          no D405: gesture, inspection, "no"
#   ./scripts/franka_video.sh follow   with the D405 on its real mount (config/d405_extrinsics.yaml, calibrated first): the follow
cd "$(dirname "$0")/.." || exit 1
if [ "$1" = follow ]; then
  E=franka_thales_experiments/config/d405_extrinsics.yaml
  lsusb -d 8086:0b5b > /dev/null || { echo "the D405 is not connected"; exit 1; }
  if ! grep -q "Hand-eye calibration of $(date +%Y)" $E && [ "${OLD_CALIB:-0}" != 1 ]; then
    echo "$E is still the old calibration: ./scripts/calib_d405.sh tag_id:=95 tag_size:=0.123 first (OLD_CALIB=1: go on anyway)"; exit 1
  fi
  export D405=1 FLANGE=1 D405_EXT=/ros2_ws/src/$E
fi
FREE=$(df --output=avail -BG . | tail -1 | tr -dc 0-9)
[ "$FREE" -ge 5 ] || { echo "only $FREE GB free on the disk: not started"; exit 1; }
trap : INT TERM   # Ctrl-C stops franka_voice.sh, then the video is made here
BEFORE=$(ls -td experiment_logs/franka_voice_*/ 2>/dev/null | head -1)
D405=${D405:-0} REC_VIDEO=1 ./scripts/franka_voice.sh
RUN=$(ls -td experiment_logs/franka_voice_*/ 2>/dev/null | head -1)
[ -n "$RUN" ] && [ "$RUN" != "$BEFORE" ] && [ -s "$RUN/d455.csv" ] || { echo "no video: the run did not start"; exit 1; }
echo "making the video ..."
python3 scripts/make_video.py "$RUN"
