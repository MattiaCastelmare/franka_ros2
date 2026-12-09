"""ThrottledLogger (rate-limited log lines) and PerfTimer (named-stage timings)."""

from __future__ import annotations




class ThrottledLogger:
    """Rate-limited logging: tlog = ThrottledLogger(node.get_logger(), period_s=1.0); if tlog.due(t): tlog.info('...')."""

    def __init__(self, logger, *, period_s: float = 1.0) -> None:
        self._logger = logger
        self._period = period_s
        self._last_t: float = -period_s  # ensures first call fires

    def due(self, t: float) -> bool:
        """Return ``True`` (and update timestamp) if at least *period_s* elapsed."""
        if t - self._last_t >= self._period:
            self._last_t = t
            return True
        return False

    def info(self, msg: str) -> None:
        """Log at INFO level (unconditionally — gate with :meth:`due`)."""
        self._logger.info(msg)

    def debug(self, msg: str) -> None:
        """Log at DEBUG level (unconditionally — gate with :meth:`due`)."""
        self._logger.debug(msg)

    def warn(self, msg: str) -> None:
        """Log at WARN level (unconditionally — gate with :meth:`due`)."""
        self._logger.warn(msg)

    @property
    def last_t(self) -> float:
        return self._last_t

    @last_t.setter
    def last_t(self, value: float) -> None:
        self._last_t = value


# MOVED here from utils/node_utils.py (Phase 2): a wall-clock profiler is
# observability, not perception-message construction.
import time  # noqa: E402


class PerfTimer:
    """Wall-clock timings of named stages: with perf('tf'): ...; perf.summary() -> 'tf=1.2ms  mask=3.4ms'."""

    def __init__(self):
        self._ms: dict[str, float] = {}

    def __call__(self, key: str) -> '_TimerCtx':
        return _TimerCtx(self._ms, key)

    def set(self, key: str, ms: float) -> None:
        """Record a stage timed by the caller, in milliseconds.

        For the intervals a context manager cannot wrap — a blocking wait whose
        duration is the measurement, a span that starts in one thread's callback
        and ends in another's loop.
        """
        self._ms[key] = float(ms)

    def summary(self) -> str:
        return '  '.join(f'{k}={v:.1f}ms' for k, v in self._ms.items())


class _TimerCtx:
    """Context manager returned by PerfTimer.__call__."""

    def __init__(self, store: dict, key: str):
        self._s = store
        self._k = key

    def __enter__(self):
        self._t0 = time.perf_counter()
        return self

    def __exit__(self, *_):
        self._s[self._k] = (time.perf_counter() - self._t0) * 1000.0


# ── CBF episode diagnostic ───────────────────────────────────────────────────


