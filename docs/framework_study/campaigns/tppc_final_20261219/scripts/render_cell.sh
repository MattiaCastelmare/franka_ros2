#!/bin/bash
# TPPC final campaign (2026-12-19): + BOX marker for a static box (x,y,z,r,hx,hy,hz). Before: hard-constraint ablation campaign (2026-12-16): copy of R10 render_ref.sh; only the raw output directory (evidence videos/raw) and the xresize path changed.
# R10 REF visual assessment (2026-12-16): copy of render_r6.sh that ALSO draws the commander's NOMINAL PATH (circle
# centre (0.4, 0, 0.45), r 0.25, plane x = 0.4, from fr3_control.yaml / scenarios.yaml) as 72 small green spheres
# (r 4 mm, namespace nominal_path). Visualisation only, nothing in the controller. Otherwise unchanged.
# R6 (2026-12-02): copy of R4 render_wei.sh + FIXED CAMERA: the GUI camera pose is re-asserted every ~1 s during
# the capture (the R6 iteration-1 renders drifted). Otherwise unchanged.
# R4 copy of viz_opt_ab_20261201/render_playback.sh: static obstacles given as a list "x,y,z,r;..." (one marker each,
# radius r), raw output in wei_circulation_20261201/videos/raw. Otherwise unchanged.
# viz_opt_ab_20261201: render ONE recorded headless run AFTER the simulation (no controller running).
# Gazebo log playback of the state recorded by the ign wrapper (every 0.02 s sim), GUI with the fixed camera of the
# earlier DIAG videos, continuous play from T0-1 s (seek-only playback does not apply one-time changes).
# The STATIC ball's one-time placement is missing from the periodic state log, so it is drawn as a marker
# (sphere, radius 0.05 m, the obstacle's colour) at its recorded ground-truth pose; it never moves after the episode
# start, when both obstacles are placed (truth.npz). Capture: ximagesrc at 30 fps + (wall, sim) clock pairs, retimed
# to 1x sim time by post.py.
# usage: render_wei.sh <tag> <rec dir (container)> <T0 sim s> <duration s> "<x,y,z,r;...>"
set -u
TAG=$1; REC=$2; T0=$3; DUR=$4; MK=${5:-}
E=$(cd $(dirname $0)/.. && pwd); RAW=$HOME/franka_baseline_evidence/cbf_reactivity/tppc_final_20261219/videos/raw; mkdir -p $RAW
PART=vizpb_$TAG
RES=/ros2_ws/install/franka_description/share:/ros2_ws/install/franka_simulation/share/franka_simulation/worlds
CAM="pose: {position: {x: 1.018, y: -0.628, z: 0.742}, orientation: {x: -0.1793, y: 0.0520, z: 0.9435, w: 0.2737}}"
ign_() { docker exec -e IGN_PARTITION=$PART franka_ros2 bash -c "$1"; }
ctl() { ign_ "ign service -s /world/default/playback/control --reqtype ignition.msgs.LogPlaybackControl --reptype ignition.msgs.Boolean --timeout 5000 --req '$1'" >/dev/null; }
clk() { ign_ "timeout 3 ign topic -e -t /world/default/clock -n 1" 2>/dev/null | awk '/sim/{f=1} f&&/^ *sec:/{s=$2} f&&/^ *nsec:/{n=$2} f&&/}/{printf "%d.%09d", s, n; exit}'; }
docker exec -d -e DISPLAY=$DISPLAY -e IGN_PARTITION=$PART -e IGN_GAZEBO_RESOURCE_PATH=$RES -e GZ_SIM_RESOURCE_PATH=$RES \
  franka_ros2 bash -c "ign gazebo --playback $REC -v 2 > $REC/../playback_$TAG.log 2>&1"
until xwininfo -root -tree 2>/dev/null | grep -q '"ign-gazebo-gui"'; do sleep 1; done
WID=$(xwininfo -root -tree | grep '"ign-gazebo-gui"' | awk '{print $1}' | head -1)
sleep 8
for k in 1 2 3; do python3 -I $(dirname $0)/xresize.py $WID 1368 731; sleep 2
  xwininfo -id $WID | grep -q 'Width: 1368' && xwininfo -id $WID | grep -q 'Height: 731' && break; done
for i in $(seq 1 20); do ign_ "ign service -s /gui/move_to/pose --reqtype ignition.msgs.GUICamera --reptype ignition.msgs.Boolean --timeout 2000 --req '$CAM'" 2>/dev/null | grep -q 'data: true' && break; sleep 1; done
S0=$(python3 -c "t=$T0-1.0; s=int(t); print(f'seek: {{sec: {s}, nsec: {int(round((t-s)*1e9))}}}, pause: true')")
ctl "$S0"; sleep 2
i=0; IFS=';' read -ra MKS <<< "$MK"; for m in "${MKS[@]}"; do [ -z "$m" ] && continue; i=$((i+1))
  IFS=',' read -r BX BY BZ BR HX HY HZ <<< "$m"
  if [ -n "${HX:-}" ]; then TY=BOX; SC=$(python3 -c "print(f'x: {2*$HX}, y: {2*$HY}, z: {2*$HZ}')")   # final campaign: box obstacle
  else TY=SPHERE; D=$(python3 -c "print(2*$BR)"); SC="x: $D, y: $D, z: $D"; fi
  ign_ "ign service -s /marker --reqtype ignition.msgs.Marker --reptype ignition.msgs.Empty --timeout 3000 --req 'action: ADD_MODIFY, ns: \"static_ball_truth\", id: $i, type: $TY, pose: {position: {x: $BX, y: $BY, z: $BZ}}, scale: {$SC}, material: {ambient: {r: 0.9, g: 0.3, b: 0.3, a: 1}, diffuse: {r: 0.9, g: 0.3, b: 0.3, a: 1}}'" >/dev/null
done
for j in $(seq 0 71); do read PY PZ <<< $(python3 -c "import math; a=2*math.pi*$j/72; print(f'{0.25*math.cos(a):.4f} {0.45+0.25*math.sin(a):.4f}')")
  ign_ "ign service -s /marker --reqtype ignition.msgs.Marker --reptype ignition.msgs.Empty --timeout 3000 --req 'action: ADD_MODIFY, ns: \"nominal_path\", id: $((j+1)), type: SPHERE, pose: {position: {x: 0.4, y: $PY, z: $PZ}}, scale: {x: 0.008, y: 0.008, z: 0.008}, material: {ambient: {r: 0.2, g: 0.9, b: 0.3, a: 1}, diffuse: {r: 0.2, g: 0.9, b: 0.3, a: 1}}'" >/dev/null
done
sleep 2
VID=$RAW/$TAG.mkv; CLK=$RAW/$TAG.clock; rm -f $VID
env -u GST_PLUGIN_PATH /usr/bin/gst-launch-1.0 -q -e ximagesrc xid=$WID use-damage=false show-pointer=false \
  ! video/x-raw,framerate=30/1 ! videoconvert ! x264enc speed-preset=ultrafast tune=zerolatency qp-min=10 qp-max=18 \
  ! matroskamux ! filesink location=$VID &
GST=$!
( while kill -0 $GST 2>/dev/null; do
    ign_ "ign service -s /gui/move_to/pose --reqtype ignition.msgs.GUICamera --reptype ignition.msgs.Boolean --timeout 2000 --req '$CAM'" >/dev/null 2>&1
    sleep 1; done ) &
CAMLOOP=$!
echo "rec_start_wall $(date +%s.%N)" > $CLK
sleep 1
ctl 'pause: false'
LOGEND=$(docker exec franka_ros2 python3 -c "import sqlite3; print(sqlite3.connect('$REC/state.tlog').execute('select max(time_recv) from messages').fetchone()[0]/1e9)")
END=$(python3 -c "print(min($T0+$DUR+0.3, $LOGEND-0.02))")   # never beyond the end of the log
while :; do S=$(clk); [ -n "$S" ] && echo "$(date +%s.%N) $S" >> $CLK
  [ -n "$S" ] && python3 -c "import sys; sys.exit(0 if $S >= $END else 1)" && break; done
ctl 'pause: true'; sleep 1
kill -INT $GST; wait $GST
kill $CAMLOOP 2>/dev/null
docker exec franka_ros2 pkill -9 -f "ign gazebo --playback $REC"
docker exec franka_ros2 bash -c 'for p in $(pgrep -f "ign gazebo"); do tr "\\0" "\\n" < /proc/$p/environ 2>/dev/null | grep -qx "IGN_PARTITION='$PART'" && kill -9 $p; done'; sleep 2   # playback ignores SIGINT
echo "render $TAG done: $(wc -l < $CLK) clock pairs"
