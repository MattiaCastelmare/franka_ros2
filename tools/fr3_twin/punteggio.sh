#!/bin/bash
# punteggio.sh <log glob prefix> [label]: the user's goals for one configuration (10/12/2026)
#   held >= 86 % | re-offers (fewer = better; bench 8 %) | hand force > 15 N | grasp within 10 s | never closed empty | hand still -> close median < 5 s
R=/home/thales/Desktop/franka_ros2/risultati
P=$1; N=${2:-$1}
cat $R/${P}*.log | awk -v N="$N" '
/handover_manager\]: .*offer it another way/ {ro++}
/grasp_sim\]: trial [0-9]+ [a-z]+:/ {n++; if ($0 ~ /SUCCESS/) s++; if ($0 ~ /closed empty/) e++; if ($0 ~ /no grasp/) g++; if ($0 ~ /dropped/) d++; if ($0 ~ /reflex/) r++;
  if ($0 ~ /offer it another way/) rt++;
  match($0,/hand force [0-9.]+/); f=substr($0,RSTART+11,RLENGTH-11)+0; if (f>15) hf++; if (f>mf) mf=f;
  match($0,/CLOSE after [0-9.]+/); c=substr($0,RSTART+12,RLENGTH-12)+0; if (c>10) slow++;
  if (match($0,/clearance -?[0-9.]+ cm/)) {cl=substr($0,RSTART+10,RLENGTH-13)+0; if (cl < 0.5) ct++}}
END {printf "%s: held %d/%d (%.0f %%) | contact (bench: < 5 mm) %d (%.0f %%) | trials with a re-offer %d (%.0f %%), requests %d | hand >15 N %d (max %.0f N) | close >10 s %d | closed empty %d | no grasp %d | dropped %d | reflex %d\n",
  N, s, n, (n ? 100*s/n : 0), ct, (n ? 100*ct/n : 0), rt, (n ? 100*rt/n : 0), ro, hf, mf, slow, e, g, d, r;
  if (n) printf "   SCORE = held %% - 1 x re-offer %% - 2 x contact %% = %.1f   (bench: 86.8 - 7.8 - 2 x 3.1 = 72.8)\n", 100*s/n - 100*rt/n - 2*100*ct/n}'
B=$(ls -d $R/bag_${P}* 2>/dev/null | sed 's#/home/thales/Desktop/franka_ros2#/ros2_ws/src#' | tr '\n' ' ')
if [ -n "$B" ]; then
  L=$(docker exec franka_ros2 bash -c "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && python3 /ros2_ws/src/tools/fr3_twin/still_to_close.py $B 2>/dev/null" | grep -E '^N ')
  echo "   hand still -> close: $L"
fi
