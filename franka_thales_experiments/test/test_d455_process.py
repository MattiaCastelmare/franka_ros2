"""23/12/2026: the D455 object detector in a process of its own (nodes/d455_object.D455Object): every new frame processed once, never the
same one twice, and the default launch as before (the part inside object_in_hand)."""
import os
import threading
import time
from types import SimpleNamespace

from franka_thales_experiments.nodes import d455_object as M


def test_worker_takes_every_new_frame_once(monkeypatch):
    monkeypatch.setattr(M.rclpy, 'ok', lambda *a, **k: True)
    seen = []
    part = SimpleNamespace(done=None, rgb=None)

    def poll():
        if part.rgb is not None and part.rgb is not part.done:
            part.done = part.rgb
            seen.append(part.rgb)
    part.poll = poll
    host = SimpleNamespace(part=part, stopping=threading.Event())
    t = threading.Thread(target=M.D455Object.worker, args=(host,), daemon=True)
    t.start()
    frames = [object() for _ in range(20)]
    for f in frames:
        part.rgb = f
        end = time.monotonic() + 1.0
        while part.done is not f and time.monotonic() < end:
            time.sleep(0.001)
    host.stopping.set()
    t.join(1.0)
    assert seen == frames


def test_launch_keeps_the_part_inside_by_default():
    p = os.path.join(os.path.dirname(__file__), '..', 'launch', 'handover.launch.py')
    s = open(p).read()
    assert "DeclareLaunchArgument('d455_process', default_value='false'" in s
    assert "and not d455_apart" in s
