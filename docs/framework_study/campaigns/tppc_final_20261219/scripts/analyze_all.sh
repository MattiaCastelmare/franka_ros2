#!/bin/bash
# TPPC final campaign: post-run analysis, IN THE CONTAINER. Arguments: ID:CELL pairs (matrix id : cell id, e.g.
# AS1:B01, PM1:V302r1, RS1:RS1). Writes $CR/analysis: verify_cells.json, <ID>_circ.{json,npz} (R, P),
# <ID>_tppc.{json,npz} (A: shadow v0, for the engagement record), <ID>_passage.json (all).
CR=/home/user/tppc_final_20261219
source /ros2_ws/install/setup.bash
cd /tmp
mkdir -p $CR/analysis
cell() { ls -d $CR/cells/$1_* | head -1; }
cells=(); for p in "$@"; do cells+=("$(cell ${p#*:})"); done
python3 -B $CR/scripts/verify_cells.py "${cells[@]}" > $CR/analysis/verify_cells.json 2> $CR/analysis/verify_cells.err || echo "verify failed"
for p in "$@"; do id=${p%%:*}; d=$(cell ${p#*:})
  case $id in
    A*) python3 -B $CR/scripts/tppc_analysis.py $d $CR/metrics/$id.json $CR/analysis/${id}_tppc --paired 0 > $CR/analysis/${id}_tppc.log 2>&1 || echo "$id tppc failed" ;;
    R*|P*) python3 -B $CR/scripts/circ_analysis.py $d $CR/metrics/$id.json $CR/analysis/${id}_circ --paired 12 > $CR/analysis/${id}_circ.log 2>&1 || echo "$id circ failed" ;;
  esac
  python3 -B $CR/scripts/passage.py $d $CR/metrics/$id.json > $CR/analysis/${id}_passage.json 2> $CR/analysis/${id}_passage.err || echo "$id passage failed"
done
echo done
