#!/bin/bash
# 23/12/2026: after the diagnosis round, the frozen CB3 on the 146 only if it passed the 22 on both seeds (>= 17 complete, hand <= 10 N) and the real robot is off
cd ~/Git/franka_ros2 || exit 1
until grep -q ^FINE risultati/vasca_giroF3_2026-12-23.log 2>/dev/null; do sleep 5; done
python3 - <<'PY' || { echo "CB3 non passa le 22: 146 non lanciate"; exit 0; }
import json,glob,re,sys
ok=lambda r:r["success"] and not r.get("reoffers") and r["hand_force_max_n"]<=10 and r["bump_n"]<30 and (r.get("close_s") or 99)<=7
C=[]
for v in ('CB3L','CB3L_s1'):
    R=[r for f in glob.glob(f'risultati/{v}_*.jsonl') if re.fullmatch(rf'{v}_\d+\.jsonl',f.split('/')[-1]) for r in map(json.loads,open(f))]
    C.append((sum(map(ok,R)),len(R)))
print('CB3 sulle 22 (complete, prove):',C); sys.exit(0 if all(c>=17 and n==22 for c,n in C) else 1)
PY
if pgrep -f "[r]os2_control_node|[f]ranka_voice.sh" >/dev/null; then echo "robot vero acceso: 146 non lanciate"; exit 0; fi
python3 tools/fr3_twin/prese_lab/vasca.py 10 tools/fr3_twin/prese_lab/giro146_CB3.json 2>&1 | tee risultati/vasca_giro146_CB3_2026-12-23.log
