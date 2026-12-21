#!/bin/bash
# Start the campaign runner once the AC adapter is online (plan section 9, change 2). Exits after starting it.
D=$(cd $(dirname $0) && pwd)
while [ "$(cat /sys/class/power_supply/ACAD/online)" != "1" ]; do sleep 30; done
echo "$(date -Is) AC online; settling 120 s"; sleep 120
while pgrep -f "render_cell.sh|render_set.sh" >/dev/null; do sleep 30; done     # renders use the same container
echo "$(date -Is) starting runner"
cd $D && python3 -I campaign_runner.py run >> ../logs/runner.out 2>&1
echo "$(date -Is) runner exited"
