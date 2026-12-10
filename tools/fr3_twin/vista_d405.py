#!/usr/bin/env python3
"""10/12/2026 (the user: "show me in a window what the D405 sees, the object's segmentation in green, in real time"): the D405 colour
image with the object's mask (/handover/d405_object_mask, object_in_hand) in green and the hands' mask (/handover/d405_hands_mask) in
blue, the hold label (/handover/d405_hold: 1 held, 2 empty hand, 3 object alone, 0 nothing) and the phase written on it.
In the twin's container (domain 87):  python3 vista_d405.py"""
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int8, String

HOLD = {0: 'nothing', 1: 'HELD', 2: 'empty hand', 3: 'object alone'}


def to_np(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
    if m.encoding.lower().startswith('rgb'):
        a = a[..., ::-1]
    return np.ascontiguousarray(a[..., :3]) if a.shape[2] >= 3 else np.repeat(a, 3, 2)


class Vista(Node):
    def __init__(self):
        super().__init__('vista_d405')
        self.obj = self.hands = None
        self.hold, self.phase = -1, ''
        self.create_subscription(Image, '/handover/d405_object_mask', lambda m: setattr(self, 'obj', m), 2)
        self.create_subscription(Image, '/handover/d405_hands_mask', lambda m: setattr(self, 'hands', m), 2)
        self.create_subscription(Int8, '/handover/d405_hold', lambda m: setattr(self, 'hold', int(m.data)), 5)
        self.create_subscription(String, '/handover/grasp_phase', lambda m: setattr(self, 'phase', m.data.split('|')[0]), 5)
        self.create_subscription(Image, '/d405/d405/color/image_raw', self.on_img, 2)
        cv2.namedWindow('D405', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('D405', 960, 720)

    def mask(self, m, shape, max_age=0.3):
        if m is None:
            return None
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width)
        return cv2.resize(a, (shape[1], shape[0]), interpolation=cv2.INTER_NEAREST) > 127

    def on_img(self, m):
        img = to_np(m).copy()
        for msk, col in ((self.mask(self.hands, img.shape), (255, 120, 0)), (self.mask(self.obj, img.shape), (0, 255, 0))):
            if msk is not None and msk.any():
                img[msk] = (0.45 * img[msk] + 0.55 * np.array(col)).astype(np.uint8)
                cs, _ = cv2.findContours(msk.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(img, cs, -1, col, 2)
        cv2.putText(img, f'{self.phase}  D405: {HOLD.get(self.hold, "?")}', (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.putText(img, 'green = object, blue = hand', (10, img.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.imshow('D405', img)
        cv2.waitKey(1)


def main():
    rclpy.init()
    rclpy.spin(Vista())


if __name__ == '__main__':
    main()
