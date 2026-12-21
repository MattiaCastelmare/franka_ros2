#!/bin/bash
# Start this campaign's runner after the TPPC campaign's AC waiter has run its runner (plan §3): never two Gazebo
# runners at once, and only on AC power. Exits after the runner.
D=$(cd $(dirname $0) && pwd); TW=$D/../../tppc_on_off_20261218/logs/ac_waiter.out
until grep -q "runner exited" $TW 2>/dev/null; do sleep 30; done
while [ "$(cat /sys/class/power_supply/ACAD/online)" != "1" ]; do sleep 30; done
while pgrep -f "campaign_runner.py run|render_cell.sh|render_set.sh" >/dev/null; do sleep 30; done
echo "$(date -Is) starting runner"
cd $D && python3 -I campaign_runner.py run >> ../logs/runner.out 2>&1
echo "$(date -Is) runner exited rc=$?"
