#!/usr/bin/env python3
"""12/12/2026 (the user: "the twin with the same proportions of Hz as the real pipeline"): rates of the perception topics of a running
twin on their header stamps (sim time), over a window of wall seconds. python3 hz_vivo.py [wall_s]"""
import sys, time, importlib
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as Q
T = {'/d405/d405/color/camera_info': 'sensor_msgs/msg/CameraInfo', '/camera/camera/color/camera_info': 'sensor_msgs/msg/CameraInfo',
     '/d405/d405/object_mask': 'sensor_msgs/msg/Image', '/handover/d405_hands_mask': 'sensor_msgs/msg/Image',
     '/handover/hand_object': None, '/handover/hand_tracking_raw': None, '/handover/grasp_pose': None, '/handover/d405_object': None,
     '/handover/d455_object': None}
rclpy.init(); n = rclpy.create_node('hz_vivo')
types = dict(n.get_topic_names_and_types()) if False else {}
time.sleep(2.0)
for name, ts in n.get_topic_names_and_types():
    if name in T and T[name] is None:
        T[name] = ts[0]
st = {k: [] for k in T}
def cb(k):
    def f(m):
        h = getattr(m, 'header', None)
        if h is not None and h.stamp.sec:
            st[k].append(h.stamp.sec + 1e-9 * h.stamp.nanosec)
    return f
for k, ty in T.items():
    if ty is None:
        continue
    pk, _, cl = ty.split('/')
    n.create_subscription(getattr(importlib.import_module(f'{pk}.msg'), cl), k, cb(k), Q)
t0 = time.time(); W = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
while time.time() - t0 < W:
    rclpy.spin_once(n, timeout_sec=0.05)
for k, v in st.items():
    v = np.unique(np.array(v))
    if len(v) > 3:
        d = np.diff(v); span = v[-1] - v[0]
        print(f'{k:40s} {len(v) / span:6.1f} Hz (sim), interval p50 {1000 * np.median(d):.0f} ms p95 {1000 * np.percentile(d, 95):.0f} ms, n {len(v)}')
    else:
        print(f'{k:40s} n {len(v)}')
