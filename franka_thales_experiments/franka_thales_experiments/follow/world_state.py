"""The world state (24/11/2026 evening, the user: "no deductions from the phases: having done the LIFT does not mean having the object.
One world state from the sensors and one universal method: it decides what the robot does and what the voice answers").

  gripper  'armed' | 'closed_empty' | 'closed_object' | 'unknown'   from the gripper state estimator AS THE FOLLOW READS IT (on_belief:
           the nets of D405 + D455, the pad witness, the depth in the gripper, the D455 veto). 'unknown' = no estimate for 0.5 s: TRANSIENT,
           the decisions wait for it to become known again (docs/STATE_MACHINE.md)
  hand     'none' | 'empty' | 'object'   the tracker's hand (fresh) and the evidence of an object in it (D455 / D405)

A change counts once it holds world_stable_s (no single frame decides). holding / given_empty / last_fired of the follow are READ from
here (properties): the phases never write the content of the gripper any more. Without an estimator at all (no /handover/gripper_belief
ever, e.g. a twin without the gripper state) they keep the old flags, written as before."""
import json

GRIPPER_FROM_BELIEF = {(1, 0): 'armed', (1, 1): 'armed', (0, 1): 'closed_object', (0, 0): 'closed_empty'}


def gripper_of(b):
    """The world-state gripper from a belief (t, armed, object), or 'unknown' without one."""
    return 'unknown' if b is None else GRIPPER_FROM_BELIEF[(int(b[1]), int(b[2]))]


class WorldStateMixin:
    def world_init(self):
        self.world = dict(gripper='unknown', gripper_t=-1e9, hand='none', hand_t=-1e9)
        self._cand = {'gripper': (None, None), 'hand': (None, None)}
        self.world_seen_belief = False   # an estimator has run at least once: from then on the content comes only from it
        self.world_pub_t = -1e9

    # --- the content of the gripper, read from the world state (with an estimator); the old flags otherwise
    @property
    def holding(self):
        if getattr(self, 'world_seen_belief', False):
            return self.world['gripper'] == 'closed_object'
        return getattr(self, '_holding_flag', False)

    @holding.setter
    def holding(self, v):
        self._holding_flag = bool(v)

    @property
    def given_empty(self):
        if getattr(self, 'world_seen_belief', False):
            return self.world['gripper'] == 'closed_empty'
        return getattr(self, '_given_empty_flag', False)

    @given_empty.setter
    def given_empty(self, v):
        self._given_empty_flag = bool(v)

    @property
    def last_fired(self):
        if getattr(self, 'world_seen_belief', False):
            return self.world['gripper'] in ('closed_empty', 'closed_object')
        return getattr(self, '_last_fired_flag', False)

    @last_fired.setter
    def last_fired(self, v):
        self._last_fired_flag = bool(v)

    def hand_world_now(self, now):
        """'none' | 'empty' | 'object' from the tracker and the object evidence."""
        if not self.hand_fresh(now):
            return 'none'
        obj = (now - getattr(self, 'last_object_t', -1e9) <= 0.5) or (hasattr(self, 'd455_held') and self.d455_held(now))
        return 'object' if obj else 'empty'

    def update_world(self, now):
        """Once per step: the raw readings, a change committed after world_stable_s; transitions logged and published."""
        b = self.belief(now) if hasattr(self, 'belief') else None
        if b is not None:
            self.world_seen_belief = True
        raw = dict(gripper=gripper_of(b), hand=self.hand_world_now(now))
        stable = getattr(self, 'world_stable_s', 0.3)
        for k in ('gripper', 'hand'):
            if raw[k] == self.world[k]:
                self._cand[k] = (None, None)
                continue
            cand, since = self._cand[k]
            if cand != raw[k]:
                self._cand[k] = (raw[k], now)
                continue
            # 'unknown' commits only after 0.5 s (the estimator's own staleness); a known state after world_stable_s
            if now - since >= (0.5 if raw[k] == 'unknown' else stable):
                old = self.world[k]
                self.world[k], self.world[k + '_t'] = raw[k], now
                self._cand[k] = (None, None)
                self.get_logger().info(f'world state: {k} {old} -> {raw[k]} (phase {self.phase})')
                self.publish_world(now, event=f'{k}:{old}->{raw[k]}')
        if now - self.world_pub_t >= 0.1:
            self.publish_world(now)

    def publish_world(self, now, event=''):
        self.world_pub_t = now
        if getattr(self, 'world_pub', None) is not None:
            from std_msgs.msg import String
            self.world_pub.publish(String(data=json.dumps(dict(gripper=self.world['gripper'], hand=self.world['hand'], phase=self.phase,
                                                               event=event, estimator=self.world_seen_belief))))
