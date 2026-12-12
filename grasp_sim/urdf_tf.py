"""10/12/2026 (lockstep twin): robot_state_publisher's /tf of the movable joints, computed in the MuJoCo world from the joint
states it publishes (same values, same stamp). robot_state_publisher runs outside the lockstep (C++): its /tf would come at a
time the master cannot know; in lockstep its /tf is remapped away and the world publishes these (its /tf_static stays)."""
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def _origin(j):
    o = j.find('origin')
    xyz = np.array([float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()])
    rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
    return xyz, Rotation.from_euler('xyz', rpy)   # URDF rpy: fixed axes x, y, z = R = Rz Ry Rx


class RobotTF:
    def __init__(self, urdf_xml):
        root = ET.fromstring(urdf_xml)
        self.joints = []
        for j in root.findall('joint'):
            typ = j.get('type')
            if typ in ('fixed', 'floating', 'planar'):
                continue
            ax = j.find('axis')
            axis = np.array([float(v) for v in (ax.get('xyz') if ax is not None else '1 0 0').split()])
            mim = j.find('mimic')
            mimic = (mim.get('joint'), float(mim.get('multiplier', '1')), float(mim.get('offset', '0'))) if mim is not None else None
            xyz, R0 = _origin(j)
            self.joints.append((j.get('name'), typ, j.find('parent').get('link'), j.find('child').get('link'), xyz, R0, axis, mimic))

    def fast_init(self):
        """Closed-form quaternions per joint (scipy per joint per step cost ~0.3 ms at 1 kHz)."""
        self._fast = []
        for name, typ, parent, child, xyz, R0, axis, mimic in self.joints:
            self._fast.append((name, typ, parent, child, xyz, R0.as_quat(), axis / max(np.linalg.norm(axis), 1e-12), R0.apply(axis), mimic))

    def transforms(self, q):
        if getattr(self, '_fast', None) is None:
            self.fast_init()
        out = []
        for name, typ, parent, child, xyz, q0, axis, axis_p, mimic in self._fast:
            v = q.get(name)
            if v is None and mimic is not None and mimic[0] in q:
                v = mimic[1] * q[mimic[0]] + mimic[2]
            if v is None:
                continue
            if typ == 'prismatic':
                out.append((parent, child, xyz + axis_p * v, q0))
                continue
            s_, c_ = np.sin(0.5 * v), np.cos(0.5 * v)
            bx, by, bz, bw = axis[0] * s_, axis[1] * s_, axis[2] * s_, c_
            ax, ay, az, aw = q0
            out.append((parent, child, xyz, (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                                             aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)))
        return out

    def transforms_slow(self, q):
        """q: {joint name: value} -> [(parent, child, translation (3,), quaternion x y z w)] of the movable joints in q."""
        out = []
        for name, typ, parent, child, xyz, R0, axis, mimic in self.joints:
            v = q.get(name)
            if v is None and mimic is not None and mimic[0] in q:
                v = mimic[1] * q[mimic[0]] + mimic[2]
            if v is None:
                continue
            if typ == 'prismatic':
                p, R = xyz + R0.apply(axis * v), R0
            else:
                p, R = xyz, R0 * Rotation.from_rotvec(axis * v)
            out.append((parent, child, p, R.as_quat()))
        return out
