"""Stage 5 P1 (experiment/cbf-reactivity): stamped nominal and its age gate.

Pure Python (utils/stamped_nominal.py): the gate's verdicts, its precedence, the statistics the
diagnostic topic carries, and the commander-side dual publisher (fake publishers and clock).
"""
import os

import pytest
import yaml

from franka_experiments.utils.stamped_nominal import (
    NOMINAL_DIAG_FIELDS, REJECT_FUTURE, REJECT_NONE, REJECT_RECEIPT, REJECT_STALE,
    DualNominalPublisher, NominalAgeStats, nominal_age_gate)

KW = dict(max_age=0.05, nom_timeout=0.5, future_tol=0.005)


def test_fresh_sample_passes_and_reports_its_age():
    ok, why, age = nominal_age_gate(10.020, 10.000, 10.010, **KW)
    assert ok and why == '' and age == pytest.approx(0.020)


def test_nothing_received_is_rejected():
    assert nominal_age_gate(1.0, None, None, **KW)[:2] == (False, REJECT_NONE)
    assert nominal_age_gate(1.0, 0.9, None, **KW)[:2] == (False, REJECT_NONE)


def test_stale_publication_is_rejected_although_receipt_is_fresh():
    # the Stage 1 failure: received 1 ms ago, published 95 ms ago -> the legacy receipt gate
    # accepts it, the publication-age gate does not
    ok, why, age = nominal_age_gate(20.000, 19.905, 19.999, **KW)
    assert (ok, why) == (False, REJECT_STALE) and age == pytest.approx(0.095)
    assert 20.000 - 19.999 < KW['nom_timeout']          # what the legacy gate would see


def test_age_bound_is_strict_at_max_age():
    assert nominal_age_gate(1.05, 1.0, 1.0, **KW)[1] == REJECT_STALE
    assert nominal_age_gate(1.0499, 1.0, 1.0, **KW)[0]


def test_future_stamp_means_two_clocks_and_is_rejected():
    ok, why, age = nominal_age_gate(100.0, 100.01, 99.999, **KW)
    assert (ok, why) == (False, REJECT_FUTURE) and age < 0
    assert nominal_age_gate(100.0, 100.004, 99.999, **KW)[0]   # inside the tolerance


def test_receipt_timeout_is_kept_so_stamped_is_never_looser():
    ok, why, _ = nominal_age_gate(10.0, 9.99, 9.4, max_age=0.0, nom_timeout=0.5, future_tol=0.005)
    assert (ok, why) == (False, REJECT_RECEIPT)


def test_zero_max_age_disables_only_the_age_bound():
    assert nominal_age_gate(10.0, 9.7, 9.99, max_age=0.0, nom_timeout=0.5, future_tol=0.005)[0]
    assert nominal_age_gate(10.0, 10.1, 9.99, max_age=0.0, nom_timeout=0.5,
                            future_tol=0.005)[1] == REJECT_FUTURE


def test_precedence_future_before_receipt_before_stale():
    # future AND receipt-stale -> 'future' (the clock problem is the root cause to report)
    assert nominal_age_gate(10.0, 10.2, 9.0, **KW)[1] == REJECT_FUTURE
    # receipt-stale AND publication-stale -> 'receipt_timeout'
    assert nominal_age_gate(10.0, 9.0, 9.0, **KW)[1] == REJECT_RECEIPT


def test_stats_interval_and_skipped_samples():
    st = NominalAgeStats(nominal_period=0.01)
    for t in (1.00, 1.01, 1.02, 1.05, 1.05, 1.06):          # one gap of 3 periods, one repeat
        st.on_sample(t)
    assert st.n_taken == 6
    assert st.interval == pytest.approx(0.01)
    assert st.n_skipped == 2                                # 1.03 and 1.04 never taken
    st.on_tick(False, REJECT_STALE); st.on_tick(True, ''); st.on_tick(False, REJECT_FUTURE)
    assert st.n_ticks == 3 and st.counts[REJECT_STALE] == 1 and st.counts[REJECT_FUTURE] == 1


def test_diag_layout_is_pinned():
    assert NOMINAL_DIAG_FIELDS[:5] == ('t', 'age_pub_s', 'age_rcv_s', 'interval_pub_s', 'fresh')
    assert len(NOMINAL_DIAG_FIELDS) == 12


class _Pub:
    def __init__(self, log, name):
        self.log, self.name = log, name

    def publish(self, m):
        self.log.append((self.name, m))


class _Stamp:
    sec = 0
    nanosec = 0


class _Hdr:
    def __init__(self):
        self.stamp = _Stamp()


class _Stamped:
    def __init__(self):
        self.header = _Hdr()
        self.data = []


class _Now:
    def __init__(self, t):
        self.t = t

    def to_msg(self):
        s = _Stamp(); s.sec = int(self.t); s.nanosec = int(round((self.t - int(self.t)) * 1e9))
        return s


class _Clock:
    def __init__(self):
        self.t = 5.25

    def now(self):
        return _Now(self.t)


class _Legacy:
    def __init__(self, data):
        self.data = data


def test_dual_publisher_sends_stamped_first_same_data_and_legacy_unchanged():
    log = []
    clk = _Clock()
    pub = DualNominalPublisher(_Pub(log, 'legacy'), _Pub(log, 'stamped'), clk, _Stamped)
    m = _Legacy([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
    pub.publish(m)
    assert [n for n, _ in log] == ['stamped', 'legacy']
    assert log[1][1] is m
    st = log[0][1]
    assert list(st.data) == m.data
    assert st.header.stamp.sec == 5 and st.header.stamp.nanosec == 250000000


def test_yaml_default_is_unstamped():
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', 'config', 'fr3_control.yaml')) as f:
        cfg = yaml.safe_load(f)
    assert cfg['params']['nominal_source'] == 'unstamped'
    assert cfg['params']['nominal_qos_reliability'] == 'reliable'      # historical QoS
    assert cfg['topics']['qddot_nom'] == '/NS_1/qddot_nom'        # legacy topic untouched
