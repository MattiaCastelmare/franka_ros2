"""Stage 5 extension, F-8-109: the stamped-nominal start-up check of cbf_safety_filter.

nominal_source: stamped with no publisher (or only incompatible ones) must be reported as an ERROR
that says the filter will brake on every tick; a compatible publisher is accepted once and the
periodic check stops. The method is exercised on a stand-in object (no ROS graph).
"""
from types import SimpleNamespace

from rclpy.qos import QoSProfile, ReliabilityPolicy

from franka_experiments.nodes.cbf_safety_filter import CBFSafetyFilter

TYPE = 'franka_msgs/msg/Float64StampedArray'


class _Log:
    def __init__(self):
        self.err, self.infos = [], []

    def error(self, m, **_k):
        self.err.append(m)

    def info(self, m, **_k):
        self.infos.append(m)


class _Timer:
    cancelled = False

    def cancel(self):
        self.cancelled = True


def _node(pubs, reader=QoSProfile(depth=1)):
    log = _Log()
    n = SimpleNamespace(_nom_stamped_topic='/NS_1/qddot_nom_stamped', _nom_stamped_qos=reader,
                        _nom_check_ok=False, _nom_check_timer=_Timer(),
                        get_publishers_info_by_topic=lambda _t: pubs, get_logger=lambda: log)
    return n, log


def _pub(qos, typ=TYPE, name='pentagon_qddot_commander'):
    return SimpleNamespace(topic_type=typ, node_name=name, qos_profile=qos)


def test_no_publisher_is_an_error_that_names_the_consequence():
    n, log = _node([])
    CBFSafetyFilter._check_stamped_nominal(n)
    assert len(log.err) == 1 and 'brakes' in log.err[0] and 'none' in log.err[0]
    assert not n._nom_check_ok and not n._nom_check_timer.cancelled


def test_incompatible_qos_is_an_error():
    be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    n, log = _node([_pub(be)], reader=QoSProfile(depth=1))      # reliable reader, best-effort writer
    CBFSafetyFilter._check_stamped_nominal(n)
    assert len(log.err) == 1 and 'incompatible QoS' in log.err[0]


def test_wrong_type_is_an_error():
    n, log = _node([_pub(QoSProfile(depth=10), typ='std_msgs/msg/Float64MultiArray')])
    CBFSafetyFilter._check_stamped_nominal(n)
    assert len(log.err) == 1 and 'Float64MultiArray' in log.err[0]


def test_compatible_publisher_is_accepted_and_the_check_stops():
    n, log = _node([_pub(QoSProfile(depth=10))])
    CBFSafetyFilter._check_stamped_nominal(n)
    assert not log.err and len(log.infos) == 1 and n._nom_check_ok and n._nom_check_timer.cancelled
    # best-effort reader accepts a reliable writer (the P1q switch)
    n, log = _node([_pub(QoSProfile(depth=1))],
                   reader=QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    CBFSafetyFilter._check_stamped_nominal(n)
    assert not log.err and n._nom_check_ok
