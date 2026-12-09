#!/usr/bin/env python3
"""9/12/2026: the still palm's frame-to-frame speed of the tracker (HandTrackingRaw: mean of its 4 landmarks; HandState palm) in a
rosbag2 db3 (uncompressed: the twin's BAG=1) or a pickle of (stamp, bytes) per topic (the lab bag, decompressed on the host).
Still = the palm moved < 1 cm over the next 0.2 s. Lab reference (1/12 bag lab_voice_20261201_180326): raw p50 0.123 / p90 0.346 m/s,
hand_state p50 0.086 / p90 0.206 m/s.   palm_jitter.py <db3 | pkl>"""
import pickle, sqlite3, sys
import numpy as np
from rclpy.serialization import deserialize_message
from franka_thales_msgs.msg import HandTrackingRaw, HandState


def load(path):
    if path.endswith('.pkl'):
        return pickle.load(open(path, 'rb'))
    db = sqlite3.connect(path)
    T = {n: i for n, i in db.execute('select name,id from topics')}
    return {k: [(t, bytes(d)) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (T[k],))]
            for k in ('/handover/hand_tracking_raw', '/handover/hand_state') if k in T}


def stats(ts, P, name):
    ts, P = np.array(ts), np.array(P)
    dt = np.diff(ts)
    v = np.linalg.norm(np.diff(P, axis=0), axis=1) / np.maximum(dt, 1e-3)
    k = max(1, int(round(0.2 / np.median(dt))))
    still = np.r_[np.linalg.norm(P[k:] - P[:-k], axis=1) < 0.01, np.zeros(k, bool)][:len(v)]
    vs = v[still & (dt < 0.1)]
    if len(vs) < 20:
        print(f'{name}: {len(vs)} still frames only'); return
    print(f'{name:28s} n {len(ts):5d} dt {np.median(dt):.3f} s | still {len(vs):5d}: p50 {np.percentile(vs, 50):.3f} '
          f'p90 {np.percentile(vs, 90):.3f} p99 {np.percentile(vs, 99):.3f} m/s, > 0.25 m/s {100 * np.mean(vs > 0.25):.1f} %')


d = load(sys.argv[1])
for topic, cls in (('/handover/hand_tracking_raw', HandTrackingRaw), ('/handover/hand_state', HandState)):
    ts, P = [], []
    for _, b in d.get(topic, []):
        m = deserialize_message(b, cls)
        tt = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if cls is HandTrackingRaw:
            if len(m.positions) < 4:
                continue
            p = np.mean([[q.x, q.y, q.z] for q in m.positions], 0)
        else:
            q = m.palm_position
            p = np.array([q.x, q.y, q.z])
        if np.isfinite(p).all() and np.linalg.norm(p) > 0.05:
            ts.append(tt); P.append(p)
    if len(ts) > 50:
        stats(ts, P, topic)
