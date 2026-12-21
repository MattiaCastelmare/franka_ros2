#!/bin/bash
# 10/12/2026 (the user: "if I launch lab voice, all the other processes stop for the run"): frees the lab PC for a KUKA run.
# Called by ~/Desktop/kuka-thales/scripts/pc_local.sh when lab_voice / lab_follow / lab_grasp / lab_give start (not on --stop),
# so lab_voice.sh itself is unchanged. It can also be run by hand:  ./tools/fr3_twin/libera_pc_per_kuka.sh [<pid of the run>]
#   1. writes .hand_tmp/h2r/out/LAB_RUN with the run's PID: twin_run*.sh do not start a new twin while that PID lives
#   2. stops on the host, by PID, the twin and bench scripts of this repo (twin_run*, simula.py, fr3_replay, bench/coda queues)
#   3. stops the franka_ros2 container (the twin, the benches and their GPU memory); the KUKA runs in kuka-thales only
# What was stopped goes to .hand_tmp/lab_switch.log, to restart it after the run. Daniele's containers are never touched.
REPO=$(cd "$(dirname "$0")/../.." && pwd); OUT=$REPO/.hand_tmp/h2r/out; LOG=$REPO/.hand_tmp/lab_switch.log
RUN_PID=${1:-$PPID}
mkdir -p "$OUT"; echo "$RUN_PID" > "$OUT/LAB_RUN"
{
  echo "== $(date '+%F %T') KUKA run (pid $RUN_PID): the PC freed"
  # 21/12/2026 (the user: "the simulation stops for a moment until the end of the lab voice run on the real robot, then goes on"):
  # the parallel twins (containers fr3_g*, queue analisi/parallelo.py) are FROZEN, not stopped: they keep their memory, use no CPU / GPU
  # time, and go on from where they were when the run's process ends (also after Ctrl-C or a crash of the run)
  Q=$(pgrep -f '[p]ython3 .*analisi/parallelo\.py'); G=$(docker ps --filter name='^fr3_g[0-9]+$' --filter status=running --format '{{.Names}}')
  if [ -n "$G" ]; then
    [ -n "$Q" ] && kill -STOP $Q
    docker pause $G > /dev/null && echo "   twins frozen: $(echo $G | wc -w) containers, queue ${Q:-none}"
    setsid nohup bash -c 'while kill -0 "$(cat "$1")" 2>/dev/null; do sleep 1; done
      docker unpause $2 > /dev/null 2>&1; [ -n "$3" ] && kill -CONT $3 2>/dev/null
      echo "== $(date "+%F %T") KUKA run over: twins going on" >> "$4"' ripresa_gemelli "$OUT/LAB_RUN" "$(echo $G)" "$(echo $Q)" "$LOG" > /dev/null 2>&1 < /dev/null &
  fi
  # host processes of the twin / benches: only shells, python and docker clients, whose command line names this repo's tools
  PIDS=$(ps -eo pid=,comm=,args= | awk -v me=$$ -v run="$RUN_PID" '
    $1!=me && $1!=run && ($2=="bash" || $2=="sh" || $2 ~ /^python/ || $2=="docker" || $2=="timeout" || $2=="tee") &&
    ($0 ~ /tools\/fr3_twin\/(twin_run|simula|fr3_replay|gemello_|smoke_)/ || $0 ~ /\.hand_tmp\/h2r\/[A-Za-z0-9_]+\.sh/ ||
     $0 ~ /docker exec[^|]* franka_ros2 /) &&
    $0 !~ /libera_pc_per_kuka/ && $0 !~ /kuka-thales/ {print $1}')
  for p in $PIDS; do echo "   stop pid $p: $(ps -o args= -p $p | cut -c1-200)"; done
  [ -n "$PIDS" ] && kill -TERM $PIDS 2>/dev/null
  if [ "$(docker inspect -f '{{.State.Running}}' franka_ros2 2>/dev/null)" = true ]; then
    echo "   running in franka_ros2:"; docker exec franka_ros2 ps -eo pid=,args= 2>/dev/null | grep -v -E ' (ps|bash)( |$)' | cut -c1-200 | sed 's/^/      /'
    docker stop -t 8 franka_ros2 > /dev/null && echo "   container franka_ros2 stopped (docker start franka_ros2 after the run)"
  fi
  sleep 1; [ -n "$PIDS" ] && for p in $PIDS; do kill -0 $p 2>/dev/null && kill -KILL $p 2>/dev/null && echo "   pid $p killed"; done
  rm -f "$OUT/TWIN_RUNNING"
} >> "$LOG" 2>&1
grep -c "stop pid\|container franka_ros2 stopped" <(sed -n "/pid $RUN_PID)/,\$p" "$LOG") | { read n; [ "$n" -gt 0 ] && echo "   FR3 twin / benches stopped for this run ($n, list in franka_ros2/.hand_tmp/lab_switch.log)"; true; }
sed -n "/pid $RUN_PID)/,\$p" "$LOG" | grep -q "twins frozen" && echo "   FR3 twins frozen: they go on by themselves when this run closes"; true
