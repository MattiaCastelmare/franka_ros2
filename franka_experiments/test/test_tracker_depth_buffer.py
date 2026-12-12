"""The tracker's aligned-depth buffer (pipeline mode) across a looped bag (12/12/2026)."""

import threading
import types

from franka_experiments.nodes.human_tracker import HumanTracker


def _tracker():
    t = types.SimpleNamespace(depth_cond=threading.Condition(), _depths={}, sync_slop_ns=15_000_000,
                              depth_wait_s=0.0, stop_event=threading.Event())
    t.depth_cb = types.MethodType(HumanTracker.depth_cb, t)
    t._matching_depth = types.MethodType(HumanTracker._matching_depth, t)
    return t


def _msg(ns):
    m = types.SimpleNamespace()
    m.header = types.SimpleNamespace(stamp=types.SimpleNamespace(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000))
    return m


def test_keeps_the_last_eight_images():
    t = _tracker()
    for k in range(20):
        t.depth_cb(_msg(1_000_000_000 * 100 + k * 33_000_000))
    assert len(t._depths) == 8
    assert t._matching_depth(1_000_000_000 * 100 + 19 * 33_000_000) is not None


def test_a_looped_bag_matches_again():
    t = _tracker()
    end = 1_000_000_000 * 250
    for k in range(10):
        t.depth_cb(_msg(end + k * 33_000_000))
    start = 1_000_000_000 * 100                 # the bag starts over: stamps 150 s back
    for k in range(3):
        t.depth_cb(_msg(start + k * 33_000_000))
    assert t._matching_depth(start + 2 * 33_000_000) is not None
    assert max(t._depths) < end
