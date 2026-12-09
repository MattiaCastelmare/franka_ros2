#!/bin/bash
# Il FR3 con gli stessi ingressi veri del KUKA in una run del lab (la tua mano vera, l'oggetto misurato dalla D405), poi il moto del
# FR3 nelle stesse colonne del KUKA. Sostituisce scripts/franka_replay.sh del repo KUKA sul PC del lab.
#   ./fr3_replay.sh <run>        es. ./fr3_replay.sh lab_voice_20261201_101500   (cartella in KUKA_REPO/experiment_logs)
#   CELLA=franka (default)  la mano vera ripulita (salti del tracker tolti, 3 Hz, 65 ms in anticipo: strumenti/true_hand.py), solo i
#                           tratti in cui porgi (strumenti/segments.py), spostata davanti al FR3 dove ci arriva (strumenti/prep_fr3.py)
#   CELLA=kuka              il FR3 al posto del KUKA, la mano grezza della run com'e' (12-13/11: 0/32 prese, il FR3 non parte: le
#                           finestre iniziano a mano gia' arrivata e la mano spesso e' fuori dalla sua portata)
# Serve experiment_logs/<run>/person.npz + person.json (li scrive run_report.py a fine run). Risultati in experiment_logs/<run>/franka/:
# motion_fr3.csv e segments_fr3.csv (stesse colonne di motion_kuka.csv / segments_kuka.csv), trials.jsonl, confronto in fondo a
# report.md. ~1-2 min di simulazione per tentativo. NON lanciarlo mentre il robot vero gira (CPU e GPU servono alla percezione).
set -e
B=$(cd "$(dirname "$0")" && pwd)
WS=${FR3_WS:-$(cd "$B/../.." && pwd)}   # 1/12: the franka_ros2 repo is the workspace (/ros2_ws/src)
KUKA_REPO=${KUKA_REPO:-$HOME/Desktop/kuka-thales}
NAME=${FR3_CONTAINER:-franka_ros2}
CELLA=${CELLA:-franka}
[ -n "$1" ] || { sed -n 2,13p "$0"; exit 1; }
RUN=$(basename "$1"); L=$KUKA_REPO/experiment_logs/$RUN
[ -f "$L/person.npz" ] || { echo "manca $L/person.npz (lo scrive run_report.py)"; exit 1; }
docker start $NAME > /dev/null
docker exec $NAME test -d /kuka/experiment_logs || { echo "il container non vede $KUKA_REPO: rilancia KUKA_REPO=$KUKA_REPO ./installa.sh"; exit 1; }
D=$WS/replay/$RUN; mkdir -p "$D" "$L/franka"
X="docker exec $NAME bash -lc"

# 1. ingressi: la mano della run (posizione + orientamento) e i tentativi; l'oggetto dalle dump D405 della run, se ci sono
DUMPS=$(cat "$L/dump_dir.txt" 2>/dev/null || true); DUMPS=${DUMPS/#\/ws\//\/kuka\/}
$X "python3 /ros2_ws/src/gemello/strumenti/franka_replay_prep.py /kuka/experiment_logs/$RUN /ros2_ws/src/replay/$RUN $DUMPS" > "$L/franka/prep.txt" 2>&1 \
  || { cat "$L/franka/prep.txt"; exit 1; }
source "$D/env.sh"
[ "${NWIN:-0}" -gt 0 ] || { echo "nessun tentativo nella run: niente da simulare" | tee -a "$L/franka/prep.txt"; exit 0; }
LBL=fr_${CELLA}_$RUN
if [ "$CELLA" = franka ]; then
  G=/ros2_ws/src/gemello/strumenti
  $X "cd $G && python3 true_hand.py /ros2_ws/src/replay/$RUN/hand.npz /ros2_ws/src/replay/$RUN/hand_true.npz && \
      python3 segments.py /kuka/experiment_logs /ros2_ws/src/replay segments.json && python3 prep_fr3.py /ros2_ws/src/replay" >> "$L/franka/prep.txt" 2>&1
  [ -f "$D/twin_windows.sh" ] || { echo "nessun tratto in cui porgi lungo almeno 1,5 s: niente da simulare" | tee -a "$L/franka/prep.txt"; exit 0; }
  source "$D/twin_windows.sh"; WINDOWS=$TW_WINDOWS; NWIN=$TW_NWIN; HAND=hand_true_fr
  export GRASP_SIM_TRACKER_FROM_BAG=1 GRASP_SIM_REPLAY_PATIENCE=10   # tracker con l'errore vero della run; 10 s per la presa
else
  HAND=hand
fi
echo $$ > "$B/replay.pid"

# 2. simulazione (1 kHz), giunti registrati
CELLA=$CELLA OGGETTI=lab_measured GIUNTI=1 GRASP_SIM_IN_HAND="$IN_HAND" GRASP_SIM_MEASURED="$MEASURED" TIMEOUT_S=$((NWIN * 150 + 300)) \
  LAUNCH_EXTRA="hand_replay:=/ros2_ws/src/replay/$RUN/$HAND.npz hand_replay_windows:=$WINDOWS" \
  nice -n 10 "$B/simula.py" $LBL $NWIN 0 > "$L/franka/sim.out" 2>&1 || true
cp "$WS/risultati/$LBL.jsonl" "$L/franka/trials.jsonl" 2>/dev/null || true
[ -d "$WS/risultati/bag_$LBL" ] && { rm -rf "$L/franka/bag_fr3"; cp -r "$WS/risultati/bag_$LBL" "$L/franka/bag_fr3"; }   # BAG=1: the twin's bag next to the run

# 3. moto del FR3 nelle stesse colonne del KUKA (motion_csv.py del repo KUKA)
$X "source /opt/ros/humble/setup.bash && python3 /ros2_ws/src/gemello/strumenti/franka_replay_post.py /ros2_ws/src/risultati/joints_$LBL.npz \
    /ros2_ws/src/replay/$RUN/out /ros2_ws/src/gemello/fr3_sim.urdf" > "$L/franka/post.txt" 2>&1 \
  || echo "metriche di moto non calcolate (il FR3 non si e' mosso?): vedi $L/franka/post.txt"
cp "$D/out/"* "$L/franka/" 2>/dev/null || true

# 4. confronto in fondo a report.md
if [ -f "$L/report.md" ] && [ -f "$L/franka/summary_fr3.md" ]; then
  KUKA_ROWS=$(grep -h "^| KUKA" "$L/report.md" || true)
  { echo; echo "## Il FR3 con la stessa persona (gemello FR3 a 1 kHz, cella $CELLA, fr3_replay.sh)"; echo
    echo "$NWIN tentativi rigiocati."; echo
    echo "Prove: $(python3 -c "
import json
r=[json.loads(l) for l in open('$L/franka/trials.jsonl')]
print(f\"{sum(x['success'] for x in r)}/{len(r)} tenuti; \" + '; '.join(('held' if x['success'] else str(x.get('outcome'))[:40]) for x in r))" 2>/dev/null)"; echo
    grep -h "^| robot\|^|---" "$L/franka/summary_fr3.md" | head -2
    echo "$KUKA_ROWS"; grep -h "^| FR3" "$L/franka/summary_fr3.md"; } >> "$L/report.md"
fi
rm -f "$B/replay.pid"
echo "FR3 fatto: $L/franka (trials.jsonl, motion_fr3.csv, segments_fr3.csv); risultato: $(cat "$L/franka/sim.out" | tail -1)"
