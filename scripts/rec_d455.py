#!/usr/bin/env python3
"""D455 colour frames to <out>/d455.mjpeg (JPEG frames one after the other) and d455.csv (unix time, offset, size), for the demo videos
(scripts/franka_video.sh). 23/12/2026: the raw images in the bag took 13 GB in 163 s; the camera node and the tracker are not touched.

    python3 rec_d455.py <output folder>
"""
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

TOPIC = '/camera/camera/color/image_raw'


class Rec(Node):
    def __init__(self, out):
        super().__init__('rec_d455')
        self.f, self.i = open(f'{out}/d455.mjpeg', 'wb'), open(f'{out}/d455.csv', 'w', buffering=1)
        self.off = self.n = 0
        self.sub = None
        self.create_timer(0.5, self.connect)
        self.create_timer(10.0, lambda: self.get_logger().info(f'{self.n} frames, {self.off / 1e6:.0f} MB'))

    def connect(self):
        if self.sub is None:
            pubs = self.get_publishers_info_by_topic(TOPIC)
            if pubs:   # the camera's own reliability: no lost frames when it is reliable
                rel = pubs[0].qos_profile.reliability
                rel = rel if rel in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.BEST_EFFORT) else ReliabilityPolicy.BEST_EFFORT
                self.sub = self.create_subscription(Image, TOPIC, self.on_image, QoSProfile(depth=30, reliability=rel))

    def on_image(self, m):
        now, t = time.time(), m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        t = t if abs(now - t) < 1.0 else now   # a camera clock of its own: the arrival time
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :3 * m.width].reshape(m.height, m.width, 3)
        ok, j = cv2.imencode('.jpg', img if m.encoding == 'bgr8' else img[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 93])
        if ok:
            b = j.tobytes()
            self.f.write(b)
            self.i.write(f'{t:.4f},{self.off},{len(b)}\n')
            self.off += len(b)
            self.n += 1


def main():
    rclpy.init()
    node = Rec(sys.argv[1])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.f.close()
    node.i.close()


if __name__ == '__main__':
    main()
