#!/bin/bash
# 9/12: twin_run2.sh with TRIALS (offers per object, default 2)
# 8/12: twin_run.sh with the trap ending the script on INT / TERM (twin_run.sh went on to the next attempt when killed)
# 8/12/2026: one FR3 twin run under the resource rule shared with the H2R evaluator agent:
#   waits while .hand_tmp/h2r/out/HEAVY_BUSY exists (and for no other twin), holds out/TWIN_RUNNING during the run (removed by a
#   trap on any exit), and checks the real-time factor: below RTF_MIN the run is renamed NONVALIDA_* and done again (at most twice).
#   RTF_MIN 0.34: unloaded runs of this twin give 0.37-0.41 (1 kHz physics), the loaded invalid one of 7/12 gave 0.29.
# usage: twin_run.sh <label> <seed> "<POSE_EXTRA>" "<EXEC_EXTRA>" "<VAR=val ...>"
cd "$(dirname "$0")"
H=../../.hand_tmp/h2r/out; R=../../risultati
L=$1; S=$2; PX=$3; EX=$4; EV=$5
RTF_MIN=${RTF_MIN:-0.34}
for attempt in 1 2 3; do
  [ -f $R/$L.json ] && break
  while { [ -f $H/LAB_RUN ] && kill -0 "$(cat $H/LAB_RUN)" 2>/dev/null; } || [ -f $H/HEAVY_BUSY ] || [ -f $H/TWIN_RUNNING ] || [ "$(free -m | awk 'NR==2{print $7}')" -lt 4000 ]; do sleep 30; done
  echo "$L seed $S $(date '+%H:%M')" > $H/TWIN_RUNNING
  trap 'rm -f '"$H"'/TWIN_RUNNING' EXIT; trap 'rm -f '"$H"'/TWIN_RUNNING; exit 1' INT TERM
  echo "$(date '+%H:%M') start $L (seed $S, attempt $attempt)" >> $R/gemello_8dic.log
  env $EV TIMEOUT_S=3600 POSE_EXTRA="$PX" EXEC_EXTRA="$EX" nice -n 5 python3 simula.py $L ${TRIALS:-2} $S > $R/$L.out 2>&1
  rm -f $H/TWIN_RUNNING
  rtf=$(python3 -c "import json; print(json.load(open('$R/$L.json')).get('real_time_factor') or 0)" 2>/dev/null || echo 0)
  echo "$(date '+%H:%M') end $L rtf $rtf $(tail -1 $R/$L.out)" >> $R/gemello_8dic.log
  if python3 -c "import sys; sys.exit(0 if float('$rtf') < $RTF_MIN else 1)"; then
    for e in json jsonl log out; do [ -f $R/$L.$e ] && mv $R/$L.$e $R/NONVALIDA_rtf${rtf}_$L.$e; done
    echo "$(date '+%H:%M') $L NONVALIDA (rtf $rtf < $RTF_MIN): again" >> $R/gemello_8dic.log
  fi
done
