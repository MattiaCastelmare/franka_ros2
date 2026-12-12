"""Durations, not frame counts: perception tuning that survives a rate change.

Tuning counted in FRAMES was chosen at 30 Hz and justified in seconds; a different camera profile (or librealsense
silently falling back to 15 fps) changes every duration and nothing says so. The config states durations;
:func:`frames_for` derives the counts from the rate, and :class:`FrameRateEstimator` measures the rate actually
delivered: the configured rate sizes the counters before the first frame, the measurement corrects them once settled
(a driver fallback, a USB link that cannot carry the profile, a loaded box), costing a log line instead of a silent
retune of the safety layer.
"""

from __future__ import annotations

import math
from collections import deque
from statistics import median
from typing import Deque, Optional


def frames_for(seconds: float, rate_hz: float, *, minimum: int = 1) -> int:
    """How many frames ``seconds`` lasts at ``rate_hz``, at least *minimum*.

    Rounds to nearest rather than truncating: at 30 Hz a 0.167 s window is
    5.01 frames, and ``int()`` would make it 5 by luck and 4 for a 0.166 s
    config. The floor exists because zero frames of history, of coast or of
    confirmation are all degenerate — a counter that trips on nothing.
    """
    if not (rate_hz > 0.0) or not math.isfinite(rate_hz):
        raise ValueError(f'rate_hz must be finite and positive, got {rate_hz}')
    if not math.isfinite(seconds) or seconds < 0.0:
        raise ValueError(f'seconds must be finite and >= 0, got {seconds}')
    return max(int(minimum), int(round(float(seconds) * float(rate_hz))))


def ema_alpha_for(tau_s: float, dt: float) -> float:
    """EMA weight on the PREVIOUS value for time constant ``tau_s`` over ``dt``: ``alpha = exp(-dt / tau)``, the exact
    discretisation of a first-order lag (``new = alpha * prev + (1 - alpha) * measurement``). 0.0 for ``tau_s <= 0`` or
    an unusable ``dt``.
    """
    if not (tau_s > 0.0) or not math.isfinite(tau_s):
        return 0.0
    if dt is None or not math.isfinite(dt) or dt <= 0.0:
        return 0.0
    return float(math.exp(-float(dt) / float(tau_s)))


def tau_for_alpha(alpha: float, rate_hz: float) -> float:
    """The time constant a legacy per-frame ``alpha`` meant at ``rate_hz``.

    The migration helper for the numbers already in the configs:
    ``lpf_alpha: 0.5`` at 30 Hz was a 48 ms lag, and that is the value to write
    down as a duration. Only useful for reading old tuning; nothing in the live
    path calls it.
    """
    if not (0.0 < alpha < 1.0):
        raise ValueError(f'alpha must be in (0, 1), got {alpha}')
    if not (rate_hz > 0.0):
        raise ValueError(f'rate_hz must be positive, got {rate_hz}')
    return -1.0 / (float(rate_hz) * math.log(float(alpha)))


class FrameRateEstimator:
    """The rate frames actually arrive at: a MEDIAN over a window of intervals.

    Args:
        nominal_hz: the configured rate, returned by :attr:`hz` until the window is full.
        window: intervals kept. The median, not the mean: a mean is moved by stalls (an EMA of dt read 6.8 Hz off a few
            startup hitches); a median moves only when half the window is slow.
        tol: relative change that counts as material (:meth:`add` returns True). 0.20: the processed rate breathes on
            a loaded box (49-57 Hz), while a real profile change is a factor of two.
        min_interval: frames between two reports.

    Fed from the one compute loop that consumes the frames (not thread-safe).
    """

    def __init__(self, *, nominal_hz: float = 30.0, window: int = 120,
                 tol: float = 0.20, min_interval: int = 300) -> None:
        if not (nominal_hz > 0.0):
            raise ValueError(f'nominal_hz must be positive, got {nominal_hz}')
        if int(window) < 3:
            raise ValueError(f'window must be >= 3, got {window}')
        self.nominal_hz = float(nominal_hz)
        self.window = int(window)
        self.tol = float(tol)
        self.min_interval = max(0, int(min_interval))
        self._dts: Deque[float] = deque(maxlen=self.window)
        self._n = 0
        #: Sample index of the last report, so the cooldown ticks with the
        #: frames rather than with the wall clock.
        self._last_report_n: Optional[int] = None
        #: The rate the last material change was reported at. Compared against,
        #: not recomputed: without it a rate drifting slowly across the
        #: tolerance would report a change on every single frame.
        self._reported_hz = float(nominal_hz)

    @property
    def n_samples(self) -> int:
        return self._n

    @property
    def settled(self) -> bool:
        """True once the window is full. A partial window is a claim, not data."""
        return len(self._dts) >= self.window

    @property
    def hz(self) -> float:
        """The best available rate: measured once settled, nominal before."""
        m = self.measured_hz
        return self.nominal_hz if m is None else m

    @property
    def measured_hz(self) -> Optional[float]:
        """The measurement alone, or None while the window is filling."""
        if not self.settled:
            return None
        med = median(self._dts)
        return None if med <= 0.0 else 1.0 / med

    def add(self, dt: float) -> bool:
        """Feed one inter-frame interval. True when the rate MATERIALLY changed.

        A True is the signal to re-derive the frame counts; it fires at most
        once per material change and no more often than ``min_interval`` frames.

        Implausible intervals are ignored rather than clamped: a 0 dt is a
        duplicate stamp and a 2 s one is a stall, and either one in the window
        would describe something that is not the frame rate.
        """
        if dt is None or not math.isfinite(dt) or not (1e-4 < dt < 1.0):
            return False
        self._dts.append(float(dt))
        self._n += 1
        hz = self.measured_hz
        if hz is None:
            return False
        if abs(hz - self._reported_hz) <= self.tol * self._reported_hz:
            return False
        if (self._last_report_n is not None
                and self._n - self._last_report_n < self.min_interval):
            return False
        self._reported_hz = hz
        self._last_report_n = self._n
        return True

    def reset(self) -> None:
        self._dts.clear()
        self._n = 0
        self._reported_hz = self.nominal_hz
        self._last_report_n = None
