"""Real scanned objects (meshes) in the full grasp simulation, 10/11/2026 night (the user: at least 90 % on unknown objects of a
new dataset, of sizes the Franka can take).

The meshes are those of .hand_tmp/meshes (prepare.py / fetch_gso.py: YCB, Calli et al. 2015; Google Scanned Objects, Downs et
al. ICRA 2022; convex parts by CoACD), the same files env2 trains on, by group: the training uses ycb_train and gso_train only.
GRASP_SIM_MESHES selects what scene.py registers in scene.OBJECTS (each object is a body of the MuJoCo world, so only the asked
ones): 'gso_test2' (a whole group), 'gso_test2:30' (30 of it, evenly spaced by name), 'gso_val:Some_Name' (one object), comma
separated. The keys are 'm_<name>' (letters and digits only, 20 characters): `python3 mesh_objects.py keys gso_test2:30` prints
them for the objects:= argument.

How the hand holds each one is fixed per object (random generator seeded by the name), as env2.mesh_object: an object with a
handle or a long one by one end (in the fist, or between thumb and index when thin), the others resting on the open palm on
their largest face, any yaw.
"""
import json
import os
import re
import sys
import zlib

MESH_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '.hand_tmp', 'meshes')
HANDLED = {'025_mug', '030_fork', '031_spoon', '032_knife', '033_spatula', '037_scissors', '042_adjustable_wrench',
           '043_phillips_screwdriver', '044_flat_screwdriver', '048_hammer', '050_medium_clamp', '039_key',
           'OXO_Soft_Works_Can_Opener_SnapLock', 'Diamond_Visions_Scissors_Red'}  # as env2.HANDLED
P_END_HANDLED, P_END_LONG = 0.5, 0.3


WIDE_M = 0.07  # middle dimension above this: no grasp from above when the object lies on its largest face
EDGE_THICK_M = 0.035  # GRASP_SIM_MESH_OFFER=edge: up to this thickness a wide object is held by one edge (pinch); thicker: overhang
OVERHANG_M = 0.06  # how far such an object is offered out of the hand (GRASP_SIM_MESH_OFFER=overhang)
HAND_TIP_X, HAND_EDGE_Y = 0.127, 0.041  # flat hand, hand frame: fingertips (+x) and little-finger side (+y), skin
CENTRE_MAX = (0.11, 0.03)  # the object's centre stays on the hand (a thumb on top steadies it)


def select(spec):
    """[(key, index row)] of the objects asked by a GRASP_SIM_MESHES string."""
    rows = {r['group'] + ':' + r['name']: r for r in json.load(open(os.path.join(MESH_DIR, 'processed', 'index.json'))) if r['ok']}
    out, used = [], set()
    for tok in (t for t in spec.split(',') if t):
        group, _, rest = tok.partition(':')
        if tok in rows:
            names = [tok]
        else:
            names = sorted(k for k in rows if k.startswith(group + ':'))
            if re.fullmatch(r'\d+-\d+', rest):  # 'gso_val:0-26': a slice of the sorted names (a run on a part of a group)
                names = names[int(rest.split('-')[0]):int(rest.split('-')[1])]
            elif rest.isdigit() and 0 < int(rest) < len(names):
                names = [names[int(round(i * (len(names) - 1) / (int(rest) - 1)))] for i in range(int(rest))] if int(rest) > 1 else names[:1]
        for full in names:
            key = 'm_' + re.sub(r'[^0-9A-Za-z]', '', rows[full]['name'])[:20]
            while key in used:
                key += 'x'
            used.add(key)
            out.append((key, rows[full]))
    return out


def stl_vertices(path):
    import numpy as np
    b = open(path, 'rb').read()
    n = int(np.frombuffer(b, '<u4', 1, 80)[0]) if len(b) >= 84 else -1
    if len(b) == 84 + 50 * n:
        rec = np.frombuffer(b, dtype=np.dtype([('n', '<f4', (3,)), ('v', '<f4', (3, 3)), ('a', '<u2')]), count=n, offset=84)
        return rec['v'].reshape(-1, 3).astype(np.float64)
    return np.array([[float(v) for v in line.split()[1:4]] for line in b.decode(errors='ignore').splitlines()
                     if line.strip().startswith('vertex')])


def placement(scene, name, verts):
    """(t, R) of the object frame in the hand frame, the hand posture and the palm kind."""
    import numpy as np
    rng = np.random.default_rng(zlib.crc32(name.encode()))
    X, Y, Z = np.eye(3)
    V = np.vstack(verts)
    c = V.mean(0)
    _, E = np.linalg.eigh(np.cov((V - c).T))
    ext = np.ptp((V - c) @ E, axis=0)  # along the principal axes, smallest first
    long_axis = E[:, 2]
    handled = name in HANDLED
    if (handled or ext[2] > 2.2 * ext[1]) and rng.random() < (P_END_HANDLED if handled else P_END_LONG):
        side = rng.choice([-1.0, 1.0])
        s = (V - c) @ long_axis
        end = s.max() if side > 0 else s.min()
        near = V[np.abs(s - end) < (0.025 if handled else 0.04)]
        thick = float(np.ptp((near - c) @ E[:, 1])) if len(near) > 3 else ext[1]
        if thick <= (0.06 if handled else 0.045):
            g = c + (end - side * (0.03 if thick >= 0.012 else 0.015)) * long_axis  # where the hand holds it
            R_align = np.column_stack([E[:, 0], np.cross(long_axis, E[:, 0]), long_axis])
            if thick >= 0.012:
                sgn = rng.choice([-1.0, 1.0])
                R = np.column_stack([X, -sgn * Z, sgn * Y]) @ R_align.T
                return scene._power_centre() - R @ g, R, 'power', 'SIDE'
            t, Rp = scene.object_in_hand('pen')
            R = Rp @ R_align.T
            return t - R @ g, R, 'pinch', 'SIDE'
    offer = os.environ.get('GRASP_SIM_MESH_OFFER', '')
    if offer == 'edge' and ext[1] > WIDE_M and ext[0] <= EDGE_THICK_M:
        # 11/11: a flat object wider than the gripper (a box of a film, a plate, a book) is handed over held by one edge
        # between thumb and fingers, the rest out of the hand, as phone_lab: thickness across the pinch, long axis out of the
        # hand (+z of the pen frame), the edge between the pads
        s = (V - c) @ long_axis
        g = c + float(s.min()) * long_axis
        R_align = np.column_stack([np.cross(E[:, 0], long_axis), E[:, 0], long_axis])
        t, Rp = scene.object_in_hand('pen')
        R = Rp @ R_align.T
        return t - R @ g, R, 'pinch', 'SIDE'
    R = scene._rot(Z, rng.uniform(0, 360)) @ np.column_stack([E[:, 2], E[:, 1], E[:, 0]]).T
    R = R if np.linalg.det(R) > 0 else R @ np.diag([1.0, 1.0, -1.0])
    t = np.array([rng.uniform(-0.015, 0.005), rng.uniform(-0.01, 0.01), 0.0]) - R @ c
    z = V @ R[2]
    t[2] = 0.012 - float(z.min())
    if offer in ('overhang', 'edge') and ext[1] > WIDE_M:
        # 11/11: lying on its largest face an object wider than the gripper in both directions has no grasp from above, and
        # centred on the palm none from the side (run md21_s0: 1 of 10 taken). A person offers a book, a box or a plate on the
        # open hand sticking out of it: here OVERHANG_M beyond the fingertips or beyond the little-finger side, whichever leaves
        # more of it out with its centre still on the hand.
        P = V @ R.T + t
        cx, cy = 0.5 * (P[:, 0].max() + P[:, 0].min()), 0.5 * (P[:, 1].max() + P[:, 1].min())
        sx = float(np.clip(OVERHANG_M - (P[:, 0].max() - HAND_TIP_X), 0.0, max(0.0, CENTRE_MAX[0] - cx)))
        sy = float(np.clip(OVERHANG_M - (P[:, 1].max() - HAND_EDGE_Y), 0.0, max(0.0, CENTRE_MAX[1] - cy)))
        if P[:, 0].max() + sx - HAND_TIP_X >= P[:, 1].max() + sy - HAND_EDGE_Y:
            t[0] += sx
        else:
            t[1] += sy
        return t, R, 'flat', 'UP'
    return t, R, ('flat' if float(np.ptp(z)) < 0.04 else 'cup'), 'UP'


def register(scene, spec):
    import numpy as np
    from scipy.spatial import ConvexHull
    palette = [(0.80, 0.30, 0.25, 1.0), (0.25, 0.55, 0.80, 1.0), (0.30, 0.70, 0.40, 1.0), (0.85, 0.70, 0.25, 1.0),
               (0.60, 0.40, 0.75, 1.0), (0.85, 0.50, 0.20, 1.0), (0.45, 0.45, 0.50, 1.0), (0.75, 0.75, 0.70, 1.0)]
    for key, r in select(spec):
        verts = []
        for rel in r['parts']:
            v = stl_vertices(os.path.join(MESH_DIR, rel))
            hull = ConvexHull(v)
            scene.MESH_VERTS[rel], scene.MESH_EQS[rel] = v[hull.vertices], hull.equations
            verts.append(v[hull.vertices])
        t, R, posture, palm = placement(scene, r['name'], verts)
        rgba = palette[zlib.crc32(key.encode()) % len(palette)]
        V = np.vstack(verts)
        scene.OBJECTS[key] = {'mass': float(r['mass']), 'posture': posture, 'palm': palm, 'table_only': True,
                              'dimensions': tuple(float(x) for x in np.ptp(V, axis=0)), 'in_hand': (t, R),
                              'source': r['group'] + ':' + r['name'],
                              'parts': [('mesh', (rel,), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), rgba) for rel in r['parts']]}
        scene.MESH_KEYS.append(key)


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == 'keys':
        print(','.join(k for k, _ in select(sys.argv[2])))
