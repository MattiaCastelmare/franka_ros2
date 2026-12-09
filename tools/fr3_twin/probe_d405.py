#!/usr/bin/env python3
"""8/12/2026: during a KUKA-like twin run, every 2 s: the brain's phase, the D405's optical axis, the held object and the palm in the
D405 frame, the pixels of the last D405 object mask. Diagnosis of 'false alarm: no object'.  python3 probe_d405.py <seconds>"""
import sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener
from sensor_msgs.msg import Image
from std_msgs.msg import String
sys.path.insert(0, '/ros2_ws/src/grasp_sim')
import scene

rclpy.init()
n = Node('probe_d405')
b = Buffer(); TransformListener(b, n)
st = {'phase': '?', 'mask': -1, 'hold': None}
n.create_subscription(String, '/handover/grasp_phase', lambda m: st.__setitem__('phase', m.data[:40]), 10)
n.create_subscription(Image, '/d405/d405/object_mask', lambda m: st.__setitem__('mask', int(np.count_nonzero(np.frombuffer(m.data, np.uint8)))), qos_profile_sensor_data)
from std_msgs.msg import Int8
n.create_subscription(Int8, '/handover/d405_hold', lambda m: st.__setitem__('hold', int(m.data)), 10)
end, nxt = time.time() + float(sys.argv[1]), 0.0
Rm, tm = scene.CAMERAS['d405']['pose']
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
    if time.time() < nxt:
        continue
    nxt = time.time() + 2.0
    try:
        a = b.lookup_transform('base', 'fr3_link8', Time()).transform
        o = b.lookup_transform('base', 'grasp_sim_object', Time()).transform
        h = b.lookup_transform('base', 'grasp_sim_hand', Time()).transform
    except Exception:
        continue
    R = scene.quat_matrix((a.rotation.w, a.rotation.x, a.rotation.y, a.rotation.z))
    t = np.array([a.translation.x, a.translation.y, a.translation.z])
    Rc, tc = R @ Rm, t + R @ tm
    po = np.array([o.translation.x, o.translation.y, o.translation.z]); ph = np.array([h.translation.x, h.translation.y, h.translation.z])
    print(f"{st['phase']:40s} cam {np.round(tc, 2)} axis {np.round(Rc[:, 2], 2)} obj_in_cam {np.round((po - tc) @ Rc, 2)} "
          f"palm_in_cam {np.round((ph - tc) @ Rc, 2)} mask_px {st['mask']} d405_hold {st['hold']}", flush=True)
