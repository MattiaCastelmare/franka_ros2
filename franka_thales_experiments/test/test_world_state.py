"""24/11/2026 evening: the ONE world state (follow/world_state.py, docs/STATE_MACHINE.md). The content of the gripper comes only from
the sensors: a phase (LIFT) writing holding True does not make the robot hold anything; 'unknown' is transient; the give after a grasp
waits for a known state and starts only with the gripper closed on the object."""
import pytest

from franka_thales_experiments.follow.world_state import WorldStateMixin, gripper_of


class Log:
    def info(self, *a, **k):
        pass

    warn = info


class Fake(WorldStateMixin):
    def __init__(self):
        self.world_init()
        self.t, self.phase, self.bel, self.fresh, self.last_object_t = 0.0, 'HOME', None, False, -1e9
        self.give_after_grasp, self.just_grasped, self.grasp_on, self.give_on = True, False, True, False

    def belief(self, now, max_age=0.5):
        return None if self.bel is None or now - self.bel[0] > max_age else self.bel

    def hand_fresh(self, now):
        return self.fresh

    def get_logger(self):
        return Log()

    def run(self, armed, obj, seconds, dt=0.02):
        for _ in range(int(seconds / dt)):
            self.t += dt
            self.bel = (self.t, armed, obj) if armed is not None else self.bel
            self.update_world(self.t)

    # the give decision of handover_manager, the same code
    from franka_thales_experiments.nodes.handover_manager import HandoverManager
    decide_give_after_grasp = HandoverManager.decide_give_after_grasp


def test_gripper_of():
    assert gripper_of(None) == 'unknown'
    assert gripper_of((0, 1, 0)) == 'armed' and gripper_of((0, 0, 1)) == 'closed_object' and gripper_of((0, 0, 0)) == 'closed_empty'


def test_single_frame_does_not_change_the_state():
    f = Fake()
    f.run(1, 0, 1.0)
    assert f.world['gripper'] == 'armed'
    f.run(0, 1, 0.1)                      # 0.1 s of "fired with the object": not yet
    assert f.world['gripper'] == 'armed'
    f.run(0, 1, 0.4)
    assert f.world['gripper'] == 'closed_object'


def test_unknown_is_transient():
    f = Fake()
    f.run(0, 1, 1.0)
    assert f.world['gripper'] == 'closed_object'
    f.bel = None
    f.run(None, None, 1.0)                # no estimate for 1 s: unknown
    assert f.world['gripper'] == 'unknown'
    f.run(0, 1, 0.5)                      # it comes back: known again, by itself
    assert f.world['gripper'] == 'closed_object'


def test_content_from_the_sensors_not_from_the_phase():
    f = Fake()
    f.run(0, 0, 1.0)                      # closed and empty
    f.holding, f.given_empty = True, False   # what the LIFT used to write
    assert not f.holding and f.given_empty
    f.run(0, 1, 1.0)
    assert f.holding and not f.given_empty and f.last_fired


def test_flags_without_any_estimator_as_before():
    f = Fake()                            # an estimator never ran: the old flags
    f.holding = True
    assert f.holding and not f.world_seen_belief


@pytest.mark.parametrize('armed, obj, give, decided', [
    (0, 1, True, True),     # closed with the object: give
    (0, 0, False, True),    # 174508 banana / 175418 cup: closed and empty: no give
    (1, 0, False, True),    # still armed: no give
])
def test_give_after_grasp(armed, obj, give, decided):
    f = Fake()
    f.just_grasped, f.phase = True, 'HOME'
    f.run(armed, obj, 1.0)
    f.decide_give_after_grasp(f.t)
    assert f.give_on is give and (not f.just_grasped) is decided


def test_give_waits_while_unknown_then_decides():
    f = Fake()
    f.run(0, 1, 1.0)                      # an estimator ran
    f.bel = None
    f.run(None, None, 1.0)
    f.just_grasped, f.phase = True, 'HOME'
    f.decide_give_after_grasp(f.t)
    assert not f.give_on and f.just_grasped   # waits
    f.run(0, 1, 0.5)
    f.decide_give_after_grasp(f.t)
    assert f.give_on                      # decided as soon as known
