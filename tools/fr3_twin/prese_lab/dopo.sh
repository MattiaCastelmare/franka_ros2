#!/bin/bash
# 23/12/2026: once se_passa.sh has ended (CB3 on the 146 run or refused): SB and CB3 on the 42 with seeds 2 and 3, only with the real robot off
cd ~/Git/franka_ros2 || exit 1
sleep 10; while pgrep -f "[s]e_passa.sh" >/dev/null; do sleep 5; done
if pgrep -f "[r]os2_control_node|[f]ranka_voice.sh" >/dev/null; then echo "robot vero acceso: giro H3 non lanciato"; exit 0; fi
python3 tools/fr3_twin/prese_lab/vasca.py 10 tools/fr3_twin/prese_lab/giroH3.json 2>&1 | tee risultati/vasca_giroH3_2026-12-23.log
