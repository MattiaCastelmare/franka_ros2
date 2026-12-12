"""The run's world state, from measurements, in one place (11/12/2026; the idea of tesi_federico_urbini's
docs/STATE_MACHINE.md).

Observer only: nothing decides on it. voice_commander publishes it on /kuka/world_state (JSON, on a change and
every heartbeat_s) and the bag records it, so a run's log says what was happening at each moment:

    robot    down | active | reconnecting | failed       joint states fresh, robot_activator's status
    control  position | hand_guiding | switching | unknown
    task     none | pose | starting | running | paused | lost | ending
    person   unseen | far | near                          /human/robot_distance below near_m (the narrator's)
    safety   nominal | avoiding | slack | fault           the narrator's avoidance episode; /cbf_status rows

person and safety change only after holding stable_s (no single frame decides); the others come from discrete
events. Pure Python (no ROS).
"""

from __future__ import annotations

import math
from typing import Optional, Sequence

FIELDS = ('robot', 'control', 'task', 'person', 'safety')
DEBOUNCED = ('person', 'safety')


def robot_of(ready: bool, activator: str) -> str:
    if activator == 'reconnecting':
        return 'reconnecting'
    if activator.startswith('failed'):
        return 'failed'
    return 'active' if ready else 'down'


def control_of(state: str, kind: Optional[str], robot_mode: str) -> str:
    if kind == 'mode' and state in ('starting', 'running', 'halting'):
        return 'switching'
    return robot_mode if robot_mode in ('position', 'hand_guiding') else 'unknown'


def task_of(state: str, kind: Optional[str], paused: bool, lost: bool) -> str:
    if kind == 'pose' and state != 'idle':
        return 'pose'
    if kind != 'task' or state == 'idle':
        return 'none'
    if state == 'starting':
        return 'starting'
    if state == 'halting':
        return 'ending'
    if paused:
        return 'paused'
    return 'lost' if lost else 'running'


def person_of(human_m: Optional[float], near_m: float) -> str:
    if human_m is None or not math.isfinite(human_m):
        return 'unseen'
    return 'near' if human_m < near_m else 'far'


def safety_of(avoiding: bool, cbf: Optional[Sequence[float]]) -> str:
    """cbf: /cbf_status = [n_rows, slack, fault, n_violated, ...], None without a fresh one (no CBF running)."""
    if cbf is not None and len(cbf) >= 4:
        if cbf[2] > 0.0:
            return 'fault'
        if cbf[1] > 1e-6 or cbf[3] > 0.0:
            return 'slack'
    return 'avoiding' if avoiding else 'nominal'


class WorldState:
    def __init__(self, stable_s: float = 0.3, heartbeat_s: float = 1.0):
        self.stable_s, self.heartbeat_s = stable_s, heartbeat_s
        self.state = {}
        self._cand = {}                  # debounced field -> (value, since)
        self._sent_t = -math.inf

    def update(self, now: float, raw: dict, extra: Optional[dict] = None) -> Optional[dict]:
        """raw: the FIELDS as read now; extra: context published with them (not compared). The state to publish
        when it changed or heartbeat_s passed, else None."""
        new = dict(self.state)
        for key in FIELDS:
            value = raw[key]
            if key not in DEBOUNCED or key not in self.state:
                new[key] = value
                continue
            if value == self.state[key]:
                self._cand.pop(key, None)
                continue
            cand = self._cand.get(key)
            if cand is None or cand[0] != value:
                self._cand[key] = cand = (value, now)
            if now - cand[1] >= self.stable_s - 1e-6:
                new[key] = value
                self._cand.pop(key)
        changed = new != self.state
        self.state = new
        if not changed and now - self._sent_t < self.heartbeat_s:
            return None
        self._sent_t = now
        return {**new, **(extra or {})}
