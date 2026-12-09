"""TF lookups of the robot links: at the depth frame's stamp, else the latest, else the last cached pose (older than
cache_max_age_s discarded; None = no limit). A frame missing any critical link is rejected."""
from __future__ import annotations

import time
from typing import Dict, List, Optional, Set, Tuple

import numpy as np
from rclpy.time import Time as RclpyTime
from tf2_ros import Buffer

from franka_thales_experiments.utils.distance_utils import get_rotation_from_quaternion

# Cache entry: (R, t, wall-clock timestamp of last successful lookup)
_CacheEntry = Tuple[np.ndarray, np.ndarray, float]


class TFManager:
    """Wraps a tf2 Buffer with fallback and per-frame validation semantics."""

    def __init__(
        self,
        tf_buffer: Buffer,
        base_frame: str,
        critical_links: List[str],
        throttle_s: float = 2.0,
        cache_max_age_s: Optional[float] = None,
        logger=None,
    ):
        """tf_buffer, base_frame, critical_links, throttle_s (between warnings), cache_max_age_s, logger (None = silent)."""
        self._buf      = tf_buffer
        self._base     = base_frame
        self._critical: Set[str] = set(critical_links)
        self._throttle = throttle_s
        self._max_age  = cache_max_age_s
        self._log      = logger

        self._cache: Dict[str, _CacheEntry] = {}
        self._last_warn_t = 0.0

        # Diagnostics of the last lookup_all: the pose age relative to the depth frame (a pose one /tf period old leaves the
        # arm's leading edge unmasked, read as an obstacle at ~0).
        self.last_pose_age_s: float = 0.0
        #: How many links resolved at each level: exact stamp / latest / cache.
        self.last_levels = [0, 0, 0]

    # ── Public API ───────────────────────────────────────────────────────────

    def lookup_all(
        self,
        link_names: List[str],
        stamp,
    ) -> Optional[Dict[str, Tuple[np.ndarray, np.ndarray]]]:
        """Look up all links; return None if the frame should be skipped.

        Rejection criteria (in order):
          - Any critical link is missing (no data at any fallback level)
          - Fewer than half of all requested links are available
        """
        transforms: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        failed: List[str] = []
        self.last_pose_age_s = 0.0
        self.last_levels = [0, 0, 0]

        for name in link_names:
            R, t = self._lookup_one(name, stamp)
            if R is not None:
                transforms[name] = (R, t)
            else:
                failed.append(name)

        if failed:
            self._warn(
                f'TF unavailable for: {failed} — '
                f'{len(transforms)}/{len(link_names)} links available')

        missing_critical = [lk for lk in self._critical if lk not in transforms]
        if missing_critical:
            self._warn(f'Critical links missing: {missing_critical} — skipping frame')
            return None

        if len(transforms) < len(link_names) / 2:
            self._warn(
                f'Too many TF failures ({len(failed)}/{len(link_names)}) — skipping frame')
            return None

        return transforms

    def lookup_best_effort(
        self,
        link_names: List[str],
        stamp,
    ) -> Dict[str, Tuple[np.ndarray, np.ndarray]]:
        """Best effort, never rejects: link -> (R, t) for every link resolved (for the views)."""
        transforms: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
        for name in link_names:
            R, t = self._lookup_one(name, stamp)
            if R is not None:
                transforms[name] = (R, t)
        return transforms

    # ── Internal helpers ─────────────────────────────────────────────────────

    def _lookup_one(
        self, link_name: str, stamp
    ) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        tf_time = RclpyTime(seconds=stamp.sec, nanoseconds=stamp.nanosec)
        now     = time.monotonic()

        # Level 1 — exact timestamp
        try:
            tf = self._buf.lookup_transform(self._base, link_name, tf_time)
            R, t = _extract_Rt(tf)
            self._cache[link_name] = (R, t, now)
            self._note_pose_age(stamp, tf.header.stamp, 0)
            return R, t
        except Exception:
            pass

        # Level 2 — latest available (silent: temporal mismatch is normal at high rates)
        try:
            tf = self._buf.lookup_transform(self._base, link_name, RclpyTime())
            R, t = _extract_Rt(tf)
            self._cache[link_name] = (R, t, now)
            self._note_pose_age(stamp, tf.header.stamp, 1)
            return R, t
        except Exception:
            pass

        # Level 3 — stale cache (subject to optional age limit)
        if link_name in self._cache:
            R, t, ts = self._cache[link_name]
            age = now - ts
            if self._max_age is None or age <= self._max_age:
                self._warn(f'TF using stale cache for {link_name} (age={age:.2f}s)')
                self.last_levels[2] += 1
                self.last_pose_age_s = max(self.last_pose_age_s, age)
                return R, t
            # Cache entry is too old — treat as hard failure
            self._warn(
                f'TF cache expired for {link_name} '
                f'(age={age:.2f}s > max={self._max_age:.2f}s)')

        return None, None

    def _note_pose_age(self, frame_stamp, tf_stamp, level: int) -> None:
        """Record how far behind the frame the pose actually is.

        Kept as a MAXIMUM over the links of one lookup: the mask is only as
        current as its worst link, and one lagging link is one uncovered limb.
        """
        self.last_levels[level] += 1
        age = ((frame_stamp.sec - tf_stamp.sec)
               + (frame_stamp.nanosec - tf_stamp.nanosec) * 1e-9)
        if age > self.last_pose_age_s:
            self.last_pose_age_s = age

    def _warn(self, msg: str):
        now = time.monotonic()
        if now - self._last_warn_t >= self._throttle:
            self._last_warn_t = now
            if self._log:
                self._log.warn(msg)


def _extract_Rt(tf) -> Tuple[np.ndarray, np.ndarray]:
    t = tf.transform.translation
    q = tf.transform.rotation
    R = get_rotation_from_quaternion(q)
    t_vec = np.array([t.x, t.y, t.z], dtype=np.float64)
    return R, t_vec
