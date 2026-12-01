"""Stamped nominal command (Stage 5 P1, experiment/cbf-reactivity, opt-in).

``/NS_1/qddot_nom`` is a ``Float64MultiArray``: it carries no time. The safety
filter therefore stamps it at RECEIPT (``NomSnap(data, now)``), and its only
staleness test, ``now - receipt < nom_timeout`` (0.5 s), cannot see a sample
that was published long before it was taken. Stage 1 of the root-cause study
measured exactly that: the filter running for 14 s on a nominal ≈ 95 ms old and
refreshed at ≈ 10 Hz, with every staleness check passing.

The fix has two halves, both off by default:

* the commander also publishes ``franka_msgs/Float64StampedArray`` on
  ``qddot_nom_stamped`` (:class:`DualNominalPublisher`), ``header.stamp`` taken
  from the commander's node clock immediately before publication. The legacy
  topic is published unchanged, so every other consumer is unaffected;
* the filter, with ``nominal_source: stamped``, subscribes to that topic instead
  and gates on the PUBLICATION age (:func:`nominal_age_gate`).

Clock domain. Both nodes stamp with their node clock, so under
``use_sim_time`` both are sim time and on hardware both are system time. A
mismatch (one node on sim time, the other not) shows up as an age far outside
``[-future_tol, max_age)`` and is rejected and counted, never silently accepted.

Pure Python: no rclpy import at module scope, so the gate is unit-testable
without ROS.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, Tuple

#: Layout of /NS_1/cbf_nominal_diag (Float64MultiArray), one row per QP tick in
#: nominal_source: stamped. Ages and the interval in seconds of the node clock;
#: counters cumulative since start.
NOMINAL_DIAG_FIELDS = ('t', 'age_pub_s', 'age_rcv_s', 'interval_pub_s', 'fresh',
                       'n_stale', 'n_future', 'n_receipt_timeout', 'n_none',
                       'n_ticks', 'n_taken', 'n_skipped')

#: Reasons a stamped nominal is rejected, in the order they are tested.
REJECT_FUTURE = 'future'            # publication stamp ahead of this clock
REJECT_RECEIPT = 'receipt_timeout'  # no sample received for nom_timeout
REJECT_STALE = 'stale'              # published more than max_age ago
REJECT_NONE = 'none'                # nothing received yet


def nominal_age_gate(now: float, pub_stamp: Optional[float], rcv_stamp: Optional[float], *,
                     max_age: float, nom_timeout: float,
                     future_tol: float) -> Tuple[bool, str, float]:
    """Is the stamped nominal fresh enough to filter? Returns (fresh, reason, age).

    ``age = now - pub_stamp`` is the end-to-end command age at this QP tick: the
    time since the commander published it, transport and executor wait
    included. Rejected, with the first matching reason:

    * nothing received yet (``REJECT_NONE``);
    * ``age < -future_tol`` — a stamp from the future means the two clocks are
      not the same clock, and an age computed across them means nothing;
    * ``now - rcv_stamp >= nom_timeout`` — the legacy receipt timeout, kept so
      the stamped mode is never LOOSER than the unstamped one;
    * ``age >= max_age`` — the sample is older than the filter accepts.

    ``max_age <= 0`` disables only the publication-age bound (the other three
    still apply). A rejected nominal is replaced by the caller's existing brake
    command, exactly as a receipt-stale one is today.
    """
    if pub_stamp is None or rcv_stamp is None:
        return False, REJECT_NONE, float('inf')
    age = float(now) - float(pub_stamp)
    if age < -float(future_tol):
        return False, REJECT_FUTURE, age
    if float(now) - float(rcv_stamp) >= float(nom_timeout):
        return False, REJECT_RECEIPT, age
    if max_age > 0.0 and age >= float(max_age):
        return False, REJECT_STALE, age
    return True, '', age


@dataclass
class NominalAgeStats:
    """Counters and the publication interval of the samples the filter took.

    ``interval`` is the spacing between DISTINCT publication stamps as they are
    taken (the effective update period the filter sees, not the commander's
    publication period: a sample overwritten in the depth-1 queue is never seen
    here). ``skipped`` estimates those overwritten samples from the stamp gap
    and ``nominal_period`` (0 disables the estimate).
    """
    nominal_period: float = 0.0
    last_pub: Optional[float] = None
    interval: float = float('nan')
    n_taken: int = 0
    n_skipped: int = 0
    counts: dict = field(default_factory=lambda: {REJECT_FUTURE: 0, REJECT_RECEIPT: 0,
                                                   REJECT_STALE: 0, REJECT_NONE: 0})
    n_ticks: int = 0

    def on_sample(self, pub_stamp: float) -> None:
        if self.last_pub is not None and pub_stamp > self.last_pub:
            self.interval = pub_stamp - self.last_pub
            if self.nominal_period > 0.0:
                self.n_skipped += max(int(round(self.interval / self.nominal_period)) - 1, 0)
        self.last_pub = pub_stamp
        self.n_taken += 1

    def on_tick(self, fresh: bool, reason: str) -> None:
        self.n_ticks += 1
        if not fresh:
            self.counts[reason] = self.counts.get(reason, 0) + 1


class DualNominalPublisher:
    """Drop-in for the commander's ``self.pub``: publishes every nominal twice.

    ``publish(msg)`` first publishes a ``Float64StampedArray`` with
    ``header.stamp = clock.now()`` (taken immediately before that publish) and
    the same ``data``, then the original ``Float64MultiArray`` unchanged on the
    legacy topic. Every call site of the commander keeps calling
    ``self.pub.publish(...)``, so not one of them can forget the stamp.
    """

    def __init__(self, legacy_pub, stamped_pub, clock, stamped_cls):
        self._legacy = legacy_pub
        self._stamped = stamped_pub
        self._clock = clock
        self._msg = stamped_cls()

    def publish(self, msg) -> None:
        self._msg.data = msg.data
        self._msg.header.stamp = self._clock.now().to_msg()
        self._stamped.publish(self._msg)
        self._legacy.publish(msg)
