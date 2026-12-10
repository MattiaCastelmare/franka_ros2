#!/usr/bin/env python3
"""10/12/2026: saves the D405 colour frames (every 0.3 s) during CONFIRM / FOLLOW, with the phase and the D405 hold label in the name:
what the gripper camera sees when the robot looks at the offered hand.  python3 salva_d405.py <out dir>"""
import sys, os, time, numpy as np, rclpy, cv2
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Int8
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
class S(Node):
    def __init__(self):
        super().__init__('salva_d405')
        self.phase, self.hold, self.last = '', -1, 0.0
        self.create_subscription(String, '/handover/grasp_phase', lambda m: setattr(self, 'phase', m.data.split('|')[0]), 10)
        self.create_subscription(Int8, '/handover/d405_hold', lambda m: setattr(self, 'hold', int(m.data)), 10)
        self.create_subscription(Image, '/d405/d405/color/image_raw', self.on_img, 2)
    def on_img(self, m):
        if self.phase not in ('CONFIRM', 'FOLLOW', 'DESCEND') or time.monotonic() - self.last < 0.3:
            return
        self.last = time.monotonic()
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        if m.encoding.lower().startswith('rgb'):
            a = a[..., ::-1]
        cv2.imwrite(os.path.join(out, f'{time.strftime("%H%M%S")}_{int(time.time()*10)%10}_{self.phase}_hold{self.hold}.jpg'), a)
rclpy.init(); rclpy.spin(S())
