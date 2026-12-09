"""22/11/2026 (the user: "found >= 96 %, false alarms <= 2 %, a good trade-off"): the D455 hand class "holding" in look_d455_consecutive
frames in a row starts a LOOK (only a look: the D405 confirms), like the object rule; a stale or short run, a hand not held out, the
retry pause after a D405 veto and the switch off do not."""
from franka_thales_experiments.follow.release import ReleaseMixin


class Fake(ReleaseMixin):
    def __init__(self):
        self.d455_t, self.d455_fresh, self.d455_run_t, self.d455_veto_t, self.d405_held_raw_t = -1e9, 0.3, -1e9, -1e9, -1e9
        self.legacy_start, self.look_start, self.look_n = False, False, 0
        self.d405_hits, self.start_d405_n, self.d405_raw = [], 3, []
        self.look_hits, self.look_s, self.d455_start_hits, self.d455_frames = [], 1.0, 0, []
        self.d455_start_frac, self.d455_start_conf = 0.0, 0.0
        self.look_consecutive, self.look_retry_s, self.look_holding_on = 3, 1.5, True
        self.d455_holding_run, self.held_out = (-1e9, 0), True

    def cameras_agree(self, now):
        return None

    def offered(self, now):
        return self.held_out


def test_holding_run_starts_a_look():
    f = Fake()
    f.d455_holding_run = (9.95, 3)
    assert f.start_ok(10.0) and f.look_start and 'holding' in f.look_why


def test_no_look_on_short_stale_or_off():
    f = Fake()
    f.d455_holding_run = (9.95, 2)                        # 2 frames only
    assert not f.start_ok(10.0)
    f.d455_holding_run = (9.5, 5)                         # the last count 0.5 s old
    assert not f.start_ok(10.0)
    f.d455_holding_run, f.held_out = (9.95, 5), False     # the hand not held out
    assert not f.start_ok(10.0)
    f.held_out, f.d455_veto_t = True, 9.0                 # 1 s after "your hand looks empty"
    assert not f.start_ok(10.0)
    f.d455_veto_t, f.look_holding_on = -1e9, False        # switched off
    assert not f.start_ok(10.0)


def test_retry_after_a_false_look():
    """22/11 (the user: "waiting 5 s after a false confirm makes no sense"): 1.5 s, or at once for a hand held out again."""
    f = Fake()
    f.look_retry_s, f.d455_holding_run, f.d455_veto_t = 1.5, (9.95, 3), 9.0
    assert not f.start_ok(10.0)          # 1 s after the false look, the same hand
    f.offer_t = 9.6                      # drawn back and held out again since
    assert f.start_ok(10.0)
    f.offer_t = -1e9
    f.d455_holding_run = (10.55, 3)
    assert f.start_ok(10.6)              # 1.6 s after
