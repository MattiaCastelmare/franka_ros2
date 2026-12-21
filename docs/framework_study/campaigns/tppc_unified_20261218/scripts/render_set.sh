#!/bin/bash
# Hard-constraint campaign: render recorded cells AFTER all headless runs (never while Gazebo runs).
# Adapted from R10 r5_render.sh. usage: render_set.sh <cell name, e.g. E001_S1_s0_A0> ...
# -> evidence videos/raw/<cell>.{mkv,clock,prep.json}; skips cells already rendered.
D=$(cd $(dirname $0) && pwd); RAW=$HOME/franka_baseline_evidence/cbf_reactivity/tppc_unified_20261218/videos/raw
R=/home/user/tppc_unified_20261218; mkdir -p $RAW
# reused V0 cells (L01, L02) live in the link-speed campaign
cdir() { case $1 in L0*) echo /home/user/link_speed_20261218 ;; *) echo $R ;; esac; }
if docker exec franka_ros2 pgrep -f "gz_cbf_stack|ign gazebo -s" >/dev/null; then echo "Gazebo running: refuse"; exit 1; fi
docker cp -q $D/render_prep.py franka_ros2:$R/scripts/render_prep.py
for tag in "$@"; do
  [ -s $RAW/$tag.mkv ] && { echo "$tag: already rendered"; continue; }
  id=${tag%%_*}
  docker exec franka_ros2 bash -lc "cd /tmp; python3 -B $R/scripts/render_prep.py $(cdir $tag)/cells/$tag" > $RAW/$tag.prep.json
  T0=$(python3 -c "import json; print(json.load(open('$RAW/$tag.prep.json'))['t0'])")
  DUR=$(python3 -c "import json; d=json.load(open('$RAW/$tag.prep.json')); print(round(d['t1']-d['t0']+0.5,1))")
  MK=$(python3 -c "import json; print(';'.join(','.join(map(str, o['xyz'] + [o['r']])) for o in json.load(open('$RAW/$tag.prep.json'))['static']))")
  echo "$(date +%T) render $tag T0=$T0 dur=$DUR markers=$MK"
  timeout 400 bash $D/render_cell.sh $tag $(cdir $tag)/rec/$id $T0 $DUR "$MK" 2>&1 | tail -1
done
