#!/bin/bash
# TPPC unified campaign: post-run analysis, IN THE CONTAINER. Arguments: ID:AID pairs (campaign id : cell attempt id,
# e.g. V302:V302r1, V001:L01 for the reused cells under /home/user/link_speed_20261218). Writes $CR/analysis:
# verify_cells.json, <ID>_tppc.{json,npz} (B, V0), <ID>_circ.{json,npz} (V3-V5), <ID>_encgeo.json (all).
CR=/home/user/tppc_unified_20261218
source /ros2_ws/install/setup.bash
cd /tmp
mkdir -p $CR/analysis
cell() { case $1 in L0*) ls -d /home/user/link_speed_20261218/cells/$1_* ;; *) ls -d $CR/cells/$1_* ;; esac | head -1; }
cells=(); for p in "$@"; do cells+=("$(cell ${p#*:})"); done
python3 -B $CR/scripts/verify_cells.py "${cells[@]}" > $CR/analysis/verify_cells.json 2> $CR/analysis/verify_cells.err || echo "verify failed"
for p in "$@"; do id=${p%%:*}; d=$(cell ${p#*:})
  case $id in
    B0*|V00*) python3 -B $CR/scripts/tppc_analysis.py $d $CR/metrics/$id.json $CR/analysis/${id}_tppc --paired 12 > $CR/analysis/${id}_tppc.log 2>&1 || echo "$id tppc failed" ;;
    V3*|V4*|V5*) python3 -B $CR/scripts/circ_analysis.py $d $CR/metrics/$id.json $CR/analysis/${id}_circ --paired 12 > $CR/analysis/${id}_circ.log 2>&1 || echo "$id circ failed" ;;
  esac
  python3 -B $CR/scripts/enc_geometry.py $d $CR/metrics/$id.json > $CR/analysis/${id}_encgeo.json 2> $CR/analysis/${id}_encgeo.err || echo "$id encgeo failed"
done
echo done
