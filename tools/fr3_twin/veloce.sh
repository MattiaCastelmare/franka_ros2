#!/bin/bash
# 10/12 evening: FAST screen of a variant on the objects that fail (can, box, mouse, bottle + fist-held pen, hammer, screwdriver, cube):
# 4 twins x 2 objects x 4 trials = 32 trials, give timeout 15 s, arm put home 1 s after the trial. Same physics, cameras, rates.
# usage: veloce.sh <variant script prefix, e.g. v33> <new label, e.g. f33>
S=/tmp/claude-1000/s/133849895308
V=$1; L=$2
SETS=("can,pen" "box,hammer" "mouse,screwdriver" "bottle,cube")
i=0; list=()
for x in s0_1 s0_2 s1_1 s1_2; do
  src=$S/${V}_$x.sh; dst=$S/${L}_$x.sh
  sed -E -e "s/OGGETTI=[a-z,]+/OGGETTI=${SETS[$i]}/" -e "s/export PIPELINE=/export GRASP_SIM_GIVE_TIMEOUT_S=15 GRASP_SIM_FORCE_HOME_S=1 BAG_FRAMI=${BAG_FRAMI:-1} PIPELINE=/" \
      -e "s/python3 simula.py ${V}_$x [0-9]+ [0-9]+/python3 simula.py ${L}_$x 4 0/" "$src" > "$dst"
  chmod +x "$dst"; list+=("$dst"); i=$((i+1))
done
$S/lancia_par.sh "${list[@]}"
$S/punteggio.sh ${L}_s $L
