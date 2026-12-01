"""Scene of the grasp simulation, shared by the MuJoCo and the Isaac Sim world and by the scenario node (numpy and
yaml only: Isaac Sim imports it from its own Python).

  frames   base = world (robot base on the table top, z up), as config/camera_extrinsics.yaml
  cameras  main D455 (camera_extrinsics.yaml) and gripper D405 (d405_extrinsics.yaml, on fr3_link8), intrinsics of
           the bags (handover_20261005_160359, d405_oggetti_14-10): D455 1280x720 fx 644, D405 640x480 fx 387
  hand     right hand, 21 points in MediaPipe order in the hand frame H: origin on the palm (mean of the tracker
           landmarks 0, 5, 9, 17), x wrist -> fingers, z out of the palm, y towards the little finger; capsules on the
           bones, a box for the palm, a capsule for the forearm. Three postures: cup (object on the palm), power
           (fist on a handle), pinch (thumb and index)
  objects  those of the bags, sizes from the depth inside the user's 50 contours (16/10): ball 7 cm, screwdriver
           (handle 13 x 2.8 cm), pen 14 x 1 cm, green cup held by the handle (wall only: 9.6 cm inside, wider than
           the 8 cm gripper)
"""

import os

import numpy as np
import yaml

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'franka_experiments', 'config')

Q_HOME = (-0.0101, -0.6979, 0.0071, -2.3598, 0.0022, 1.5687, 0.6939)  # first joint state of the 1005 bag
JOINTS = tuple(f'fr3_joint{i}' for i in range(1, 8))
FINGERS = ('fr3_finger_joint1', 'fr3_finger_joint2')
FINGER_OPEN_M, GRASP_FORCE_N, GRIPPER_SPEED_M_S = 0.04, 40.0, 0.1  # gripper_controller.yaml: grasp_force 40 N
# 10/11 night (the user: can it close harder before the object slips?): GRASP_SIM_FORCE_N, the force of each finger (Franka Hand: 70 N continuous)
GRASP_FORCE_N = float(os.environ.get('GRASP_SIM_FORCE_N', GRASP_FORCE_N))

# GRASP_SIM_OLD_PLACEMENT=1: the watch, hammer and phone placed in the hand as before 10/11 (a sign error, see object_in_hand)
OLD_PLACEMENT = os.environ.get('GRASP_SIM_OLD_PLACEMENT', '0') == '1'
SCREWDRIVER_BY_HANDLE = os.environ.get('GRASP_SIM_SCREWDRIVER_BY_HANDLE', '0') == '1'  # the giver holds the handle (before 10/11)
TABLE = {'pos': (0.5, 0.0, -0.02), 'half': (1.0, 0.45, 0.02)}  # top at z = 0, the robot at its end
FLOOR_Z = -0.75
PERSON_XY = (0.55, -0.85)  # where the user stands (palm in the 50 contours: x 0.26-0.71, y -0.53 - 0.0)
# 12/11/2026 (the user: "the KUKA cell with its cameras and today's hand, the Franka in place of the KUKA"): GRASP_SIM_CELL=kuka puts the
# FR3 base where the KUKA base is (base_link = base): the cabinet under it instead of the table, the floor 0.9 m down, the person at the
# robot's right (+x) as in the lab, and the main camera (D455) at the KUKA calibration (Daniele, 12/11: GRASP_SIM_MAIN_EXTRINSICS). The
# D405 stays on the FR3 hand with its own calibration: it is mounted on the gripper
CELL = os.environ.get('GRASP_SIM_CELL', 'franka')
if CELL == 'kuka':
    TABLE = {'pos': (0.0, -0.05, -0.45), 'half': (0.35, 0.30, 0.45)}  # the cabinet of sim_mujoco/cell_sim.py, top at z = 0
    FLOOR_Z = -0.9
    PERSON_XY = (0.90, 0.57)


def _quat_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _extrinsics(name):
    path = os.path.join(CONFIG, name + '.yaml')
    if name == 'd405_extrinsics' and os.environ.get('FR3_D405_EXTRINSICS'):   # 16/11: diagnostic D405 mounts (twin only)
        path = os.environ['FR3_D405_EXTRINSICS']
    with open(path, 'r', encoding='utf-8') as file:
        e = yaml.safe_load(file)
    return _quat_matrix(*(e['rotation'][k] for k in 'xyzw')), np.array([e['translation'][k] for k in 'xyz'])


# optical frames (z forward, y down): main camera in base, D405 in fr3_link8 (= fr3_link7 + 0.107 z)
CAMERAS = {
    'main': {'ns': '/camera/camera', 'frame': 'camera_color_optical_frame', 'parent': 'base',
             'size': (1280, 720), 'f': 643.0, 'pose': _extrinsics('camera_extrinsics'),
             'depth_range': (0.4, 6.0), 'noise_at_1m': 0.002},
    'd405': {'ns': '/d405/d405', 'frame': 'd405_color_optical_frame', 'parent': 'fr3_link8',
             'size': (640, 480), 'f': 387.3, 'pose': _extrinsics('d405_extrinsics'),
             'depth_range': (0.07, 1.0), 'noise_at_1m': 0.011},  # 1 mm at 0.3 m
}
LINK8_IN_LINK7 = np.array([0.0, 0.0, 0.107])
if CELL == 'kuka':
    _e = yaml.safe_load(open(os.environ.get('GRASP_SIM_MAIN_EXTRINSICS', '/ros2_ws/src/.hand_tmp/kuka_camera_extrinsics.yaml')))
    CAMERAS['main']['pose'] = (_quat_matrix(*(_e['rotation'][k] for k in 'xyzw')), np.array([_e['translation'][k] for k in 'xyz']))
    CAMERAS['main']['f'] = 644.5  # the KUKA cell's D455 (camera_info of 12/11)


def camera_info(name):
    """(width, height, K 3x3) with the principal point in the image centre."""
    c = CAMERAS[name]
    w, h = c['size']
    return w, h, np.array([[c['f'], 0.0, w / 2.0], [0.0, c['f'], h / 2.0], [0.0, 0.0, 1.0]])


class DepthNoise:
    """RealSense-like depth of one camera: noise growing with z^2, nothing outside the range (0 = no depth, as
    16UC1). The normal samples are drawn once and read from a random offset at every frame (drawing 0.9 M of
    them per D455 frame took 8 ms)."""

    def __init__(self, name, rng):
        c, (w, h) = CAMERAS[name], CAMERAS[name]['size']
        self.sigma, (self.lo, self.hi), self.rng = c['noise_at_1m'], c['depth_range'], rng
        self.normal = rng.standard_normal(2 * w * h, dtype=np.float32)

    def __call__(self, depth):
        start = int(self.rng.integers(0, self.normal.size - depth.size))
        z = depth + self.normal[start:start + depth.size].reshape(depth.shape) * (self.sigma * depth ** 2)
        return np.where((depth > self.lo) & (depth < self.hi), z, 0.0)


# ------------------------------------------------------------ hand
WRIST = (-0.070, 0.0, 0.0)
MCP = {'index': (0.020, -0.034, 0.0), 'middle': (0.025, -0.011, 0.0), 'ring': (0.021, 0.011, 0.0),
       'little': (0.012, 0.031, 0.0)}
PHALANX_M = {'index': (0.040, 0.024, 0.020), 'middle': (0.045, 0.027, 0.021), 'ring': (0.042, 0.026, 0.020),
             'little': (0.033, 0.019, 0.018)}
# flexion of MCP, PIP, DIP [deg] towards the palm side (+z); thumb CMC, MCP, IP, tip
POSTURES = {
    'cup': {'flex': {f: (20, 20, 10) for f in MCP},
            'thumb': ((-0.045, -0.025, 0.005), (-0.020, -0.050, 0.012), (0.005, -0.065, 0.022),
                      (0.025, -0.072, 0.030))},
    'power': {'flex': {f: (75, 95, 55) for f in MCP},
              'thumb': ((-0.045, -0.025, 0.005), (-0.015, -0.048, 0.015), (0.008, -0.052, 0.040),
                        (0.028, -0.040, 0.052))},
    'pinch': {'flex': {'index': (35, 45, 25), 'middle': (55, 70, 40), 'ring': (70, 85, 50), 'little': (75, 90, 55)},
              'thumb': ((-0.045, -0.025, 0.005), (-0.015, -0.050, 0.015), (0.020, -0.062, 0.040),
                        (0.050, -0.052, 0.064))},
    # flat palm, fingers nearly straight, thumb abducted in the palm plane: how a flat object (box, mouse, watch) is offered
    # (31/10: on the 'cup' posture the raised fingers and thumb stood against the sides of a box, every side grasp 'near hand')
    'flat': {'flex': {f: (5, 5, 0) for f in MCP},
             'thumb': ((-0.045, -0.025, 0.0), (-0.025, -0.058, 0.0), (-0.005, -0.078, 0.002), (0.015, -0.093, 0.004))},
}
FINGER_R, THUMB_R = 0.008, 0.010
PALM_BOX = {'pos': (-0.025, 0.0, -0.004), 'half': (0.048, 0.044, 0.012)}
FOREARM = {'from': (-0.070, 0.0, -0.004), 'to': (-0.330, 0.0, -0.020), 'r': 0.032}
SKIN = (0.87, 0.68, 0.55, 1.0)
# the giver's body, visual only (mujoco_world.place_person): frame at the hip, x along the table, facing +y (the robot side);
# the hand-over arm's shoulder at PERSON_SHOULDER, the upper arm drawn to the forearm's elbow at every step
SHIRT, TROUSERS = (0.20, 0.35, 0.60, 1.0), (0.15, 0.15, 0.20, 1.0)
PERSON_Y, PERSON_DX = -0.80, 0.12
PERSON_SHOULDER = np.array([-0.19, 0.0, 0.52])
PERSON_PARTS = [('box', (0.17, 0.10, 0.27), (0.0, 0.0, 0.27), SHIRT),                     # torso
                ('capsule', (0.05, 0.04), (0.0, 0.0, 0.58), SKIN),                       # neck
                ('sphere', (0.10,), (0.0, 0.0, 0.72), SKIN),                             # head
                ('capsule', (0.045, 0.24), (0.21, 0.0, 0.27), SHIRT),                     # the other arm, hanging
                ('sphere', (0.045,), (0.21, 0.0, 0.0), SKIN),                            # its hand
                ('capsule', (0.07, 0.38), (-0.09, 0.0, -0.40), TROUSERS),                # legs
                ('capsule', (0.07, 0.38), (0.09, 0.0, -0.40), TROUSERS)]


def hand_points(posture):
    """21 points (MediaPipe order) in the hand frame."""
    p = POSTURES[posture]
    pts = [np.array(WRIST), *map(np.array, p['thumb'])]
    for finger in ('index', 'middle', 'ring', 'little'):
        q, phi = np.array(MCP[finger]), 0.0
        pts.append(q.copy())
        for length, flex in zip(PHALANX_M[finger], p['flex'][finger]):
            phi += np.radians(flex)
            q = q + length * np.array([np.cos(phi), 0.0, np.sin(phi)])
            pts.append(q.copy())
    return np.array(pts)


BONES = ((1, 2), (2, 3), (3, 4), (5, 6), (6, 7), (7, 8), (9, 10), (10, 11), (11, 12), (13, 14), (14, 15), (15, 16),
         (17, 18), (18, 19), (19, 20))


def hand_capsules(posture):
    """(from, to, radius) in the hand frame: finger bones and the forearm (the palm is PALM_BOX)."""
    P = hand_points(posture)
    return ([(P[a], P[b], THUMB_R if a < 5 else FINGER_R) for a, b in BONES]
            + [(np.array(FOREARM['from']), np.array(FOREARM['to']), FOREARM['r'])])


def _power_centre():
    """Axis of a handle in the fist (along y): centre of the middle finger chain in x, z."""
    c = hand_points('power')[9:13].mean(0)
    return np.array([c[0], 0.0, c[2]])


# ------------------------------------------------------------ objects
# parts: (type, size, pos, quat wxyz, rgba); MuJoCo sizes: sphere (r), cylinder / capsule (r, half length along z),
# box (half sizes)
def _cup_parts(r=0.050, wall=0.002, half_h=0.040, n=20):
    green = (0.30, 0.80, 0.25, 1.0)
    parts = []
    for i in range(n):
        a = 2.0 * np.pi * i / n
        parts.append(('box', (wall, np.pi * r / n + 0.001, half_h), (r * np.cos(a), r * np.sin(a), 0.0),
                      (np.cos(a / 2), 0.0, 0.0, np.sin(a / 2)), green))
    parts.append(('cylinder', (r, 0.003), (0.0, 0.0, -half_h + 0.003), (1, 0, 0, 0), green))
    parts.append(('capsule', (0.006, 0.022), (r + 0.027, 0.0, 0.0), (1, 0, 0, 0), green))  # handle bar
    for z in (-0.022, 0.022):
        parts.append(('box', (0.014, 0.005, 0.004), (r + 0.014, 0.0, z), (1, 0, 0, 0), green))
    return parts


OBJECTS = {
    'ball': {'mass': 0.06, 'posture': 'cup', 'palm': 'UP', 'dimensions': (0.07, 0.07, 0.07),
             'parts': [('sphere', (0.035,), (0, 0, 0), (1, 0, 0, 0), (0.85, 0.10, 0.10, 1.0))]},
    'screwdriver': {'mass': 0.10, 'posture': 'power', 'palm': 'SIDE', 'dimensions': (0.21, 0.028, 0.028),
                    'parts': [('cylinder', (0.014, 0.055), (0, 0, 0), (1, 0, 0, 0), (0.10, 0.15, 0.55, 1.0)),
                              ('cylinder', (0.003, 0.050), (0, 0, -0.105), (1, 0, 0, 0), (0.70, 0.70, 0.72, 1.0))]},
    'pen': {'mass': 0.02, 'posture': 'pinch', 'palm': 'SIDE', 'dimensions': (0.14, 0.01, 0.01),
            'parts': [('cylinder', (0.005, 0.070), (0, 0, 0), (1, 0, 0, 0), (0.10, 0.30, 0.80, 1.0))]},
    'cup': {'mass': 0.12, 'posture': 'power', 'palm': 'SIDE', 'dimensions': (0.13, 0.10, 0.08),
            'parts': _cup_parts()},
}


# mode table only (not handed over: no hand pose): common small objects for the robustness tests, long axis = local z
OBJECTS.update({
    'cube': {'mass': 0.10, 'posture': 'power', 'palm': 'UP', 'dimensions': (0.05, 0.05, 0.05), 'table_only': True,
             'parts': [('box', (0.025, 0.025, 0.025), (0, 0, 0), (1, 0, 0, 0), (0.95, 0.55, 0.10, 1.0))]},
    'box': {'mass': 0.15, 'posture': 'power', 'palm': 'UP', 'dimensions': (0.06, 0.035, 0.11), 'table_only': True,
            'parts': [('box', (0.030, 0.0175, 0.055), (0, 0, 0), (1, 0, 0, 0), (0.75, 0.15, 0.15, 1.0))]},
    'can': {'mass': 0.15, 'posture': 'power', 'palm': 'UP', 'dimensions': (0.066, 0.066, 0.12), 'table_only': True,
            'parts': [('cylinder', (0.033, 0.060), (0, 0, 0), (1, 0, 0, 0), (0.70, 0.70, 0.75, 1.0))]},
    'bottle': {'mass': 0.25, 'posture': 'power', 'palm': 'UP', 'dimensions': (0.06, 0.06, 0.20), 'table_only': True,
               'parts': [('cylinder', (0.030, 0.080), (0, 0, 0), (1, 0, 0, 0), (0.15, 0.55, 0.30, 1.0)),
                         ('cylinder', (0.012, 0.035), (0, 0, 0.115), (1, 0, 0, 0), (0.15, 0.55, 0.30, 1.0)),
                         ('cylinder', (0.014, 0.008), (0, 0, 0.158), (1, 0, 0, 0), (0.9, 0.9, 0.9, 1.0))]},
    # objects never used to tune the grasps (hand-over test 31/10), out of the default lists like the table ones
    'hammer': {'mass': 0.35, 'posture': 'power', 'palm': 'SIDE', 'dimensions': (0.10, 0.028, 0.28), 'table_only': True,
               'parts': [('box', (0.011, 0.014, 0.125), (0, 0, 0), (1, 0, 0, 0), (0.55, 0.35, 0.20, 1.0)),
                         ('box', (0.013, 0.050, 0.015), (0, 0, 0.140), (1, 0, 0, 0), (0.35, 0.35, 0.38, 1.0))]},
    'mouse': {'mass': 0.10, 'posture': 'cup', 'palm': 'UP', 'dimensions': (0.06, 0.11, 0.035), 'table_only': True,
              'parts': [('box', (0.030, 0.055, 0.0175), (0, 0, 0), (1, 0, 0, 0), (0.20, 0.20, 0.22, 1.0))]},
    'watch': {'mass': 0.05, 'posture': 'pinch', 'palm': 'SIDE', 'dimensions': (0.04, 0.12, 0.012), 'table_only': True,
              'parts': [('cylinder', (0.020, 0.006), (0, 0, 0), (1, 0, 0, 0), (0.80, 0.75, 0.60, 1.0)),
                        ('box', (0.011, 0.060, 0.0015), (0, 0, -0.0045), (1, 0, 0, 0), (0.25, 0.15, 0.10, 1.0))]},
    'marker': {'mass': 0.03, 'posture': 'pinch', 'palm': 'SIDE', 'dimensions': (0.13, 0.025, 0.025), 'table_only': True,
               'parts': [('cylinder', (0.0125, 0.065), (0, 0, 0), (1, 0, 0, 0), (0.55, 0.15, 0.60, 1.0))]},
})


# objects of the KUKA lab bags of 6/11/2026, sizes from the D405 masks (mouse 11 x 6 x 4 cm, banana 18 cm, phone 15 x 7 cm) and a roll of tape; held as in those
# bags: the banana in the fist by one end, the mouse in the cupped palm along the fingers and tilted, the phone by one end, the tape on the palm
def _banana_parts(radius=0.130, half_angle=0.70, r=0.019, n=5):
    yellow = (0.90, 0.78, 0.20, 1.0)
    out = []
    half_seg = radius * half_angle / n
    for i in range(n):
        phi = -half_angle + (2 * i + 1) * half_angle / n
        beta = -phi
        out.append(('capsule', (r, half_seg), (radius * (np.cos(phi) - np.cos(half_angle)) - 0.03, 0.0, radius * np.sin(phi)),
                    (np.cos(beta / 2), 0.0, np.sin(beta / 2), 0.0), yellow))
    return out


def _tape_parts(r=0.048, wall=0.008, half_h=0.012, n=20):
    white = (0.85, 0.82, 0.70, 1.0)
    return [('box', (wall, np.pi * r / n + 0.002, half_h), (r * np.cos(a), r * np.sin(a), 0.0), (np.cos(a / 2), 0.0, 0.0, np.sin(a / 2)), white)
            for a in (2.0 * np.pi * i / n for i in range(n))]


OBJECTS.update({
    'banana_lab': {'mass': 0.12, 'posture': 'power', 'palm': 'SIDE', 'dimensions': (0.18, 0.04, 0.04), 'table_only': True, 'parts': _banana_parts()},
    'mouse_lab': {'mass': 0.10, 'posture': 'cup', 'palm': 'UP', 'dimensions': (0.11, 0.06, 0.04), 'table_only': True,
                  'parts': [('box', (0.030, 0.055, 0.018), (0, 0, 0), (1, 0, 0, 0), (0.12, 0.12, 0.14, 1.0))]},
    'phone_lab': {'mass': 0.17, 'posture': 'pinch', 'palm': 'SIDE', 'dimensions': (0.15, 0.072, 0.008), 'table_only': True,
                  'parts': [('box', (0.036, 0.074, 0.004), (0, 0, 0), (1, 0, 0, 0), (0.08, 0.10, 0.14, 1.0))]},
    'tape_lab': {'mass': 0.08, 'posture': 'cup', 'palm': 'UP', 'dimensions': (0.10, 0.10, 0.024), 'table_only': True, 'parts': _tape_parts()},
})


# 10/11/2026 (the user: the policy must generalise to as many never-seen objects as possible): a second held-out set, never used to
# tune rules, candidates or the evaluator: shapes and sizes of common things, from the same primitives. Measured at the end only.
def _bowl_parts(r=0.045, wall=0.003, half_h=0.030, n=20, rgba=(0.85, 0.45, 0.15, 1.0)):
    parts = [('box', (wall, np.pi * r / n + 0.001, half_h), (r * np.cos(a), r * np.sin(a), 0.0), (np.cos(a / 2), 0.0, 0.0, np.sin(a / 2)), rgba)
             for a in (2.0 * np.pi * i / n for i in range(n))]
    return parts + [('cylinder', (r, 0.003), (0.0, 0.0, -half_h + 0.003), (1, 0, 0, 0), rgba)]


def _u(mass, posture, palm, dims, parts):
    return {'mass': mass, 'posture': posture, 'palm': palm, 'dimensions': dims, 'table_only': True, 'parts': parts}


_I = (1, 0, 0, 0)
OBJECTS.update({
    # resting on the open palm
    'u_remote': _u(0.12, 'cup', 'UP', (0.045, 0.17, 0.02), [('box', (0.0225, 0.085, 0.010), (0, 0, 0), _I, (0.15, 0.15, 0.17, 1.0))]),
    'u_jar': _u(0.20, 'cup', 'UP', (0.07, 0.07, 0.09), [('cylinder', (0.035, 0.045), (0, 0, 0), _I, (0.80, 0.75, 0.55, 1.0))]),
    'u_glue': _u(0.04, 'cup', 'UP', (0.026, 0.026, 0.11), [('cylinder', (0.013, 0.055), (0, 0, 0), _I, (0.90, 0.85, 0.20, 1.0))]),
    'u_sponge': _u(0.03, 'cup', 'UP', (0.06, 0.09, 0.03), [('box', (0.030, 0.045, 0.015), (0, 0, 0), _I, (0.95, 0.85, 0.25, 1.0))]),
    'u_bowl': _u(0.10, 'cup', 'UP', (0.09, 0.09, 0.06), _bowl_parts()),
    'u_smallball': _u(0.04, 'cup', 'UP', (0.05, 0.05, 0.05), [('sphere', (0.025,), (0, 0, 0), _I, (0.20, 0.65, 0.85, 1.0))]),
    'u_pillbox': _u(0.05, 'cup', 'UP', (0.04, 0.04, 0.10), [('capsule', (0.020, 0.030), (0, 0, 0), _I, (0.95, 0.95, 0.95, 1.0))]),
    'u_brick': _u(0.18, 'cup', 'UP', (0.05, 0.08, 0.04), [('box', (0.025, 0.040, 0.020), (0, 0, 0), _I, (0.70, 0.30, 0.25, 1.0))]),
    'u_flashlight': _u(0.15, 'cup', 'UP', (0.032, 0.032, 0.14), [('cylinder', (0.016, 0.070), (0, 0, 0), _I, (0.25, 0.25, 0.30, 1.0)),
                                                                 ('cylinder', (0.021, 0.012), (0, 0, 0.060), _I, (0.25, 0.25, 0.30, 1.0))]),
    # held by one end between thumb and index (as the pen), the rest out
    'u_spoon': _u(0.03, 'pinch', 'SIDE', (0.035, 0.006, 0.17), [('box', (0.006, 0.002, 0.060), (0, 0, -0.025), _I, (0.75, 0.75, 0.78, 1.0)),
                                                                ('box', (0.0175, 0.003, 0.025), (0, 0, 0.060), _I, (0.75, 0.75, 0.78, 1.0))]),
    'u_toothbrush': _u(0.02, 'pinch', 'SIDE', (0.012, 0.008, 0.18), [('box', (0.006, 0.004, 0.090), (0, 0, 0), _I, (0.30, 0.75, 0.60, 1.0)),
                                                                     ('box', (0.006, 0.008, 0.015), (0, 0.004, 0.075), _I, (0.95, 0.95, 0.95, 1.0))]),
    # one end in the fist, the rest out on the thumb side (as the hammer)
    'u_wrench': _u(0.20, 'power', 'SIDE', (0.045, 0.006, 0.20), [('box', (0.010, 0.003, 0.085), (0, 0, -0.015), _I, (0.60, 0.62, 0.65, 1.0)),
                                                                 ('box', (0.0225, 0.004, 0.018), (0, 0, 0.082), _I, (0.60, 0.62, 0.65, 1.0))]),
    'u_tube': _u(0.10, 'power', 'SIDE', (0.036, 0.036, 0.16), [('cylinder', (0.018, 0.080), (0, 0, 0), _I, (0.90, 0.40, 0.55, 1.0))]),
    'u_spray': _u(0.25, 'power', 'SIDE', (0.05, 0.05, 0.17), [('cylinder', (0.025, 0.075), (0, 0, 0), _I, (0.20, 0.45, 0.80, 1.0)),
                                                              ('cylinder', (0.012, 0.010), (0, 0, 0.085), _I, (0.90, 0.90, 0.90, 1.0))]),
})
# (half height over the palm skin, lying = long axis along the fingers) / shift along the pen axis [m] / centre above the fist [m]
U_ON_PALM = {'u_remote': (0.010, False), 'u_jar': (0.045, False), 'u_glue': (0.013, True), 'u_sponge': (0.015, False), 'u_bowl': (0.030, False),
             'u_smallball': (0.025, False), 'u_pillbox': (0.020, True), 'u_brick': (0.020, False), 'u_flashlight': (0.021, True)}
U_PINCH = {'u_spoon': 0.045, 'u_toothbrush': 0.050}
U_FIST = {'u_wrench': 0.055, 'u_tube': 0.045, 'u_spray': 0.045}
UNSEEN2 = tuple(U_ON_PALM) + tuple(U_PINCH) + tuple(U_FIST)


# the table objects handed over on the open palm (posture 'cup', palm up), lying: long axis along the fingers, the half
# height above the skin [m] (box flat on its 3.5 cm side, can and bottle on their side)
UNSEEN_ON_PALM = {'cube': (0.025, False), 'box': (0.0175, True), 'can': (0.033, True), 'bottle': (0.030, True),
                  'mouse': (0.0175, False)}


FLAT_ON_PALM = ('cube', 'box', 'mouse', 'watch', 'u_remote', 'u_sponge', 'u_brick')  # offered on the flat palm; can and bottle on the cupped palm (they roll)


# 10/11/2026 night: a THIRD held-out set, for the final number only. The 19 objects above (5 lab + 14 u_*) ended up deciding
# things (close tolerances, wall candidates, frozen lock rejected), so they are a validation set by now; these 13 are run once
# with the final configuration and never looked at before. Same primitives, other shapes and sizes.
_X90 = (0.7071068, 0.0, 0.7071068, 0.0)  # a cylinder's axis turned from z to x
OBJECTS.update({
    # resting on the open palm
    'w_stapler': _u(0.22, 'cup', 'UP', (0.036, 0.15, 0.040), [('box', (0.018, 0.075, 0.008), (0, 0, -0.012), _I, (0.15, 0.20, 0.55, 1.0)),
                                                              ('box', (0.015, 0.065, 0.011), (0, 0, 0.009), _I, (0.20, 0.25, 0.65, 1.0))]),
    'w_lighter': _u(0.02, 'cup', 'UP', (0.025, 0.08, 0.012), [('box', (0.0125, 0.040, 0.006), (0, 0, 0), _I, (0.85, 0.20, 0.20, 1.0))]),
    'w_glass': _u(0.15, 'cup', 'UP', (0.07, 0.07, 0.09), _bowl_parts(r=0.035, half_h=0.045, rgba=(0.55, 0.75, 0.85, 1.0))),
    'w_deodorant': _u(0.09, 'cup', 'UP', (0.044, 0.044, 0.11), [('cylinder', (0.022, 0.055), (0, 0, 0), _I, (0.30, 0.70, 0.45, 1.0))]),
    'w_wallet': _u(0.12, 'cup', 'UP', (0.075, 0.10, 0.018), [('box', (0.0375, 0.050, 0.009), (0, 0, 0), _I, (0.40, 0.25, 0.15, 1.0))]),
    'w_dice': _u(0.03, 'cup', 'UP', (0.03, 0.03, 0.03), [('box', (0.015, 0.015, 0.015), (0, 0, 0), _I, (0.95, 0.95, 0.90, 1.0))]),
    'w_tee': _u(0.06, 'cup', 'UP', (0.07, 0.11, 0.02), [('box', (0.010, 0.050, 0.010), (0, -0.005, 0), _I, (0.85, 0.55, 0.15, 1.0)),
                                                         ('box', (0.035, 0.010, 0.010), (0, 0.055, 0), _I, (0.85, 0.55, 0.15, 1.0))]),
    # held by one end between thumb and index (as the pen), the rest out
    'w_pencil': _u(0.01, 'pinch', 'SIDE', (0.007, 0.007, 0.19), [('cylinder', (0.0035, 0.095), (0, 0, 0), _I, (0.90, 0.75, 0.15, 1.0))]),
    'w_ruler': _u(0.03, 'pinch', 'SIDE', (0.03, 0.002, 0.20), [('box', (0.015, 0.001, 0.100), (0, 0, 0), _I, (0.80, 0.80, 0.85, 1.0))]),
    # one end in the fist, the rest out on the thumb side (as the hammer)
    'w_brush': _u(0.10, 'power', 'SIDE', (0.06, 0.024, 0.20), [('cylinder', (0.012, 0.060), (0, 0, -0.040), _I, (0.55, 0.35, 0.20, 1.0)),
                                                               ('box', (0.030, 0.012, 0.040), (0, 0, 0.060), _I, (0.20, 0.20, 0.22, 1.0))]),
    'w_slimcan': _u(0.27, 'power', 'SIDE', (0.048, 0.048, 0.14), [('cylinder', (0.024, 0.070), (0, 0, 0), _I, (0.75, 0.75, 0.80, 1.0))]),
    'w_corkscrew': _u(0.09, 'power', 'SIDE', (0.08, 0.02, 0.15), [('cylinder', (0.008, 0.065), (0, 0, -0.010), _I, (0.70, 0.70, 0.72, 1.0)),
                                                                  ('box', (0.040, 0.010, 0.010), (0, 0, 0.065), _I, (0.50, 0.15, 0.15, 1.0))]),
    'w_roller': _u(0.14, 'power', 'SIDE', (0.09, 0.04, 0.17), [('cylinder', (0.008, 0.060), (0, 0, -0.025), _I, (0.30, 0.30, 0.32, 1.0)),
                                                               ('cylinder', (0.020, 0.045), (0, 0, 0.055), _X90, (0.95, 0.90, 0.60, 1.0))]),
})
W_ON_PALM = {'w_stapler': (0.020, False), 'w_lighter': (0.006, False), 'w_glass': (0.045, False), 'w_deodorant': (0.022, True),
             'w_wallet': (0.009, False), 'w_dice': (0.015, False), 'w_tee': (0.010, False)}
W_PINCH = {'w_pencil': 0.055, 'w_ruler': 0.060}
W_FIST = {'w_brush': 0.060, 'w_slimcan': 0.045, 'w_corkscrew': 0.050, 'w_roller': 0.055}
U_ON_PALM.update(W_ON_PALM), U_PINCH.update(W_PINCH), U_FIST.update(W_FIST)  # same placement code as the second set
FINAL3 = tuple(W_ON_PALM) + tuple(W_PINCH) + tuple(W_FIST)

# 12/11/2026 night: a FOURTH held-out set (the user: "90% on unknown objects"; FINAL3 is burned). Run only for the final comparison of
# the night, never used to choose anything. Other shapes and sizes than all the sets above: composite tools, discs, rings, wedges.
_Y90 = (0.7071068, 0.7071068, 0.0, 0.0)  # a cylinder's axis turned from z to y
OBJECTS.update({
    # resting on the open palm
    'z_coaster': _u(0.04, 'cup', 'UP', (0.076, 0.076, 0.008), [('cylinder', (0.038, 0.004), (0, 0, 0), _I, (0.55, 0.40, 0.25, 1.0))]),
    'z_soap': _u(0.12, 'cup', 'UP', (0.055, 0.085, 0.030), [('box', (0.0275, 0.0425, 0.015), (0, 0, 0), _I, (0.90, 0.85, 0.70, 1.0))]),
    'z_puck': _u(0.16, 'cup', 'UP', (0.076, 0.076, 0.025), [('cylinder', (0.038, 0.0125), (0, 0, 0), _I, (0.10, 0.10, 0.10, 1.0))]),
    'z_ball_big': _u(0.08, 'cup', 'UP', (0.07, 0.07, 0.07), [('sphere', (0.035,), (0, 0, 0), _I, (0.95, 0.55, 0.10, 1.0))]),
    'z_charger': _u(0.09, 'cup', 'UP', (0.045, 0.06, 0.028), [('box', (0.0225, 0.025, 0.014), (0, -0.005, 0), _I, (0.95, 0.95, 0.95, 1.0)),
                                                              ('box', (0.004, 0.006, 0.006), (0.008, 0.026, 0), _I, (0.70, 0.70, 0.72, 1.0)),
                                                              ('box', (0.004, 0.006, 0.006), (-0.008, 0.026, 0), _I, (0.70, 0.70, 0.72, 1.0))]),
    # held by one end between thumb and index
    'z_chopstick': _u(0.01, 'pinch', 'SIDE', (0.009, 0.009, 0.23), [('cylinder', (0.0045, 0.115), (0, 0, 0), _I, (0.60, 0.40, 0.20, 1.0))]),
    'z_spatula': _u(0.05, 'pinch', 'SIDE', (0.06, 0.012, 0.25), [('box', (0.006, 0.004, 0.075), (0, 0, -0.045), _I, (0.15, 0.15, 0.15, 1.0)),
                                                                ('box', (0.030, 0.002, 0.045), (0, 0, 0.075), _I, (0.85, 0.30, 0.20, 1.0))]),
    'z_key': _u(0.02, 'pinch', 'SIDE', (0.03, 0.004, 0.075), [('box', (0.015, 0.002, 0.015), (0, 0, -0.022), _I, (0.80, 0.70, 0.30, 1.0)),
                                                             ('box', (0.005, 0.002, 0.022), (0, 0, 0.015), _I, (0.80, 0.70, 0.30, 1.0))]),
    # one end in the fist, the rest out on the thumb side
    'z_mallet': _u(0.30, 'power', 'SIDE', (0.07, 0.035, 0.26), [('cylinder', (0.012, 0.090), (0, 0, -0.030), _I, (0.70, 0.55, 0.35, 1.0)),
                                                                ('cylinder', (0.0175, 0.035), (0, 0, 0.075), _Y90, (0.30, 0.30, 0.32, 1.0))]),
    'z_bottle_small': _u(0.20, 'power', 'SIDE', (0.05, 0.05, 0.16), [('cylinder', (0.025, 0.060), (0, 0, 0), _I, (0.25, 0.55, 0.85, 1.0)),
                                                                     ('cylinder', (0.011, 0.015), (0, 0, 0.075), _I, (0.95, 0.95, 0.95, 1.0))]),
    'z_flashlight2': _u(0.16, 'power', 'SIDE', (0.044, 0.044, 0.17), [('cylinder', (0.016, 0.060), (0, 0, -0.025), _I, (0.10, 0.10, 0.12, 1.0)),
                                                                      ('cylinder', (0.022, 0.025), (0, 0, 0.060), _I, (0.10, 0.10, 0.12, 1.0))]),
    'z_ladle': _u(0.12, 'power', 'SIDE', (0.08, 0.08, 0.26), [('cylinder', (0.007, 0.090), (0, 0, -0.040), _I, (0.75, 0.75, 0.78, 1.0)),
                                                              ('sphere', (0.035,), (0, 0, 0.080), _I, (0.75, 0.75, 0.78, 1.0))]),
    'z_tube_wide': _u(0.25, 'power', 'SIDE', (0.06, 0.06, 0.14), [('cylinder', (0.030, 0.070), (0, 0, 0), _I, (0.85, 0.20, 0.30, 1.0))]),
})
Z_ON_PALM = {'z_coaster': (0.004, False), 'z_soap': (0.015, True), 'z_puck': (0.0125, False), 'z_ball_big': (0.035, False),
             'z_charger': (0.014, False)}
Z_PINCH = {'z_chopstick': 0.070, 'z_spatula': 0.070, 'z_key': 0.025}
Z_FIST = {'z_mallet': 0.065, 'z_bottle_small': 0.045, 'z_flashlight2': 0.050, 'z_ladle': 0.060, 'z_tube_wide': 0.045}
U_ON_PALM.update(Z_ON_PALM), U_PINCH.update(Z_PINCH), U_FIST.update(Z_FIST)
FINAL4 = tuple(Z_ON_PALM) + tuple(Z_PINCH) + tuple(Z_FIST)

# 13/11/2026: the object of a lab run, measured from the D405 grasp dumps (KUKA): GRASP_SIM_MEASURED="lx,ly,lz,posture" a box of those
# full sizes [m] (local z = its long axis), placed in the hand by GRASP_SIM_IN_HAND="lab_measured:..." (franka_replay.sh)
if os.environ.get('GRASP_SIM_MEASURED'):
    _m = os.environ['GRASP_SIM_MEASURED'].split(',')
    _lx, _ly, _lz = (float(x) for x in _m[:3])
    OBJECTS['lab_measured'] = _u(0.10, _m[3] if len(_m) > 3 else 'pinch', 'SIDE', (_lx, _ly, _lz),
                                 [('box', (_lx / 2, _ly / 2, _lz / 2), (0, 0, 0), _I, (0.85, 0.55, 0.15, 1.0))])
FLAT_ON_PALM = FLAT_ON_PALM + ('w_stapler', 'w_lighter', 'w_wallet', 'w_dice', 'w_tee')


def hand_posture(name):
    """The hand posture holding (or, table mode, under) the object: 'flat' / 'cup' (open palm) for UNSEEN_ON_PALM."""
    if name in UNSEEN_ON_PALM or name in U_ON_PALM:
        return 'flat' if name in FLAT_ON_PALM else 'cup'
    return OBJECTS[name]['posture']


def lowest_z(name, R):
    """Lowest z of the object's parts (object frame origin at 0) for the object rotation R: put the origin at -this
    to rest it on a plane at z = 0."""
    low = np.inf
    for kind, size, pos, quat, _ in OBJECTS[name]['parts']:
        c, Rp = R @ np.asarray(pos, float), R @ quat_matrix(quat)
        if kind == 'mesh':
            low = min(low, float((MESH_VERTS[size[0]] @ R[2]).min()))
            continue
        if kind == 'sphere':
            ext = size[0]
        elif kind in ('cylinder', 'capsule'):
            az = abs(Rp[2, 2])
            ext = az * size[1] + (size[0] if kind == 'capsule' else size[0] * np.sqrt(max(0.0, 1.0 - az * az)))
        else:
            ext = float(np.abs(Rp[2, :]) @ np.asarray(size, float))
        low = min(low, c[2] - ext)
    return float(low)


def object_in_hand(name):
    """(position, rotation) of the object frame in the hand frame."""
    x, y, z = np.eye(3)
    if 'in_hand' in OBJECTS[name]:  # a real scanned object (mesh_objects.py): fixed per object
        return OBJECTS[name]['in_hand']
    if name == 'ball':  # on the palm (skin ~1.2 cm in front of the landmark plane)
        return np.array([-0.005, 0.0, 0.047]), np.eye(3)
    # 12/11/2026: GRASP_SIM_IN_HAND="<name>:ox,oy,oz,ax,ay,az" any object placed as measured in a lab run (centre, local z axis, hand frame)
    spec = dict(x.split(':', 1) for x in os.environ.get('GRASP_SIM_IN_HAND', '').split(';') if ':' in x)
    if name in spec:
        v = [float(x) for x in spec[name].split(',')]
        zl = np.array(v[3:6]) / np.linalg.norm(v[3:6])
        ref = np.array([1.0, 0.0, 0.0]) if abs(zl[0]) < 0.9 else np.array([0.0, 0.0, 1.0])
        xl = ref - (ref @ zl) * zl
        xl /= np.linalg.norm(xl)
        return np.array(v[:3]), np.column_stack([xl, np.cross(zl, xl), zl])
    if name == 'screwdriver' and os.environ.get('GRASP_SIM_SCREWDRIVER_IN_HAND'):
        # 12/11/2026: as measured in a lab run (D405 dumps of the KUKA, sim_mujoco/replay/person_*.json): handle centre and axis (from the
        # shaft towards the handle end = the object's local z) in the hand frame
        v = [float(x) for x in os.environ['GRASP_SIM_SCREWDRIVER_IN_HAND'].split(',')]
        zl = np.array(v[3:6]) / np.linalg.norm(v[3:6])
        xl = np.cross(np.array([0.0, 1.0, 0.0]), zl)
        xl /= np.linalg.norm(xl)
        return np.array(v[:3]), np.column_stack([xl, np.cross(zl, xl), zl])
    if name == 'screwdriver':
        if SCREWDRIVER_BY_HANDLE:  # until 10/11: handle in the fist, the shaft out on the thumb side
            return _power_centre() + np.array([0.0, -0.020, 0.0]), np.column_stack([x, -z, y])
        # 10/11 (the user: "offrilo dal lato opposto, tu lo tieni dalla punta"): the shaft in the fist, its tip flush with the
        # little-finger side, the whole handle out on the thumb side (1.5 cm from the fist), free for the robot
        return _power_centre() + np.array([0.0, -0.110, 0.0]), np.column_stack([x, z, -y])
    if name == 'pen':  # between thumb and index pads, along the fingers tilted 30 deg towards the palm side
        P = hand_points('pinch')
        axis = np.array([np.cos(np.radians(30)), 0.0, np.sin(np.radians(30))])
        zl = axis
        xl = np.cross(y, zl)
        return (P[4] + P[8]) / 2 + 0.02 * axis, np.column_stack([xl, np.cross(zl, xl), zl])
    if name == 'cup':  # handle bar in the fist, the cup in front of the palm, upright with the thumb up
        xl, zl = -z, -y
        return _power_centre() + 0.077 * z, np.column_stack([xl, np.cross(zl, xl), zl])
    if name in UNSEEN_ON_PALM or name in U_ON_PALM:  # objects never used to tune the grasps (31/10, 10/11): resting on the open palm
        half, lying = (UNSEEN_ON_PALM if name in UNSEEN_ON_PALM else U_ON_PALM)[name]
        return np.array([-0.005, 0.0, 0.012 + half]), (np.column_stack([y, z, x]) if lying else np.eye(3))
    if name in U_PINCH:  # as the pen, the pads 2 cm from the object's near end
        t, R = object_in_hand('pen')
        return t + U_PINCH[name] * R[:, 2], R
    if name in U_FIST:  # as the hammer: the centre this far above the fist, on the thumb side
        return _power_centre() + np.array([0.0, -U_FIST[name], 0.0]), np.column_stack([x, z, -y])
    if name == 'watch':  # held by the end of the strap between thumb and index pads, as the pen, the case out (5 cm along it)
        t, R = object_in_hand('pen')
        R = R @ np.column_stack([x, -z, y])  # the strap (local y) along the pen axis, pointing back to the hand
        if OLD_PLACEMENT:
            return t + 0.05 * R[:, 1], R
        # 10/11: R[:, 1] is minus the pen axis, so '+ 0.05 * R[:, 1]' put the case 3 cm BEHIND the pinch, inside the thumb and index
        # (1.3 cm into the hand surface), with a 3 cm stub of strap out: every grasp closed on the stub against the fingers (23/80).
        # As the comment says: the pads on the last 2 cm of the strap, the case 5 cm out from the pinch point (t is 2 cm out)
        return t - 0.03 * R[:, 1], R
    if name == 'banana_lab':  # the fist on one end, the rest out on the thumb side
        if OLD_PLACEMENT:
            return _power_centre() + np.array([0.0, 0.06, 0.0]), np.column_stack([x, -z, y])
        return _power_centre() + np.array([0.0, -0.06, 0.0]), np.column_stack([x, z, -y])  # 10/11: the hammer's sign error (it hung under the fist)
    if name == 'mouse_lab':  # along the fingers, in the cupped palm, front raised 20 deg
        a = np.radians(-20.0)
        Ry = np.array([[np.cos(a), 0.0, np.sin(a)], [0.0, 1.0, 0.0], [-np.sin(a), 0.0, np.cos(a)]])
        return np.array([0.005, 0.0, 0.045]), Ry @ np.column_stack([-y, x, z])
    if name == 'phone_lab':  # by one end between thumb and fingers, as the watch
        t, R = object_in_hand('pen')
        R = R @ np.column_stack([x, -z, y])
        if OLD_PLACEMENT:
            return t + 0.06 * R[:, 1], R
        return t - 0.04 * R[:, 1], R  # 10/11, the watch's sign error: the phone out of the hand, its last 2.4 cm between the pads
    if name == 'tape_lab':  # flat on the cupped palm
        return np.array([-0.005, 0.0, 0.032]), np.eye(3)
    if name == 'hammer':  # as the screwdriver, the fist on the lower handle (7 cm below its centre), the head out on the thumb side
        if OLD_PLACEMENT:
            return _power_centre() + np.array([0.0, 0.07, 0.0]), np.column_stack([x, -z, y])
        # 10/11: hand +y is the little-finger side (down with the thumb up), so the line above hung the hammer head DOWN, the head
        # 21 cm under the fist (in the table for a palm below 22 cm; 14/80, grasps at z ~0.1 m out of the arm's reach). As the
        # comment says: the centre 7 cm above the fist, the head (local +z) on the thumb side
        return _power_centre() + np.array([0.0, -0.07, 0.0]), np.column_stack([x, z, -y])
    if OBJECTS[name].get('table_only'):  # never in a hand: any pose (ball-like), only the table mode uses it
        return np.array([-0.005, 0.0, 0.047]), np.eye(3)
    raise KeyError(name)


def object_distance(name, p):
    """Signed distance [m] of the point p (object frame) from the object's surface, negative inside."""
    best = np.inf
    for kind, size, pos, quat, _ in OBJECTS[name]['parts']:
        q = quat_matrix(quat).T @ (np.asarray(p) - pos)
        if kind == 'mesh':  # a convex part: the largest signed distance from its faces (exact inside, a lower bound outside)
            d = float((MESH_EQS[size[0]][:, :3] @ q + MESH_EQS[size[0]][:, 3]).max())
        elif kind == 'sphere':
            d = np.linalg.norm(q) - size[0]
        elif kind == 'capsule':
            d = np.linalg.norm(q - [0.0, 0.0, np.clip(q[2], -size[1], size[1])]) - size[0]
        elif kind == 'cylinder':
            e = np.array([np.linalg.norm(q[:2]) - size[0], abs(q[2]) - size[1]])
            d = min(e.max(), 0.0) + np.linalg.norm(np.maximum(e, 0.0))
        else:
            e = np.abs(q) - size
            d = min(e.max(), 0.0) + np.linalg.norm(np.maximum(e, 0.0))
        best = min(best, d)
    return float(best)


def hand_rotation(palm_kind, palm, yaw_deg=0.0, tilt_deg=0.0):
    """Hand frame in base. UP: palm up, fingers away from the user; SIDE: thumb up, palm towards the robot base.
    Then tilt_deg about the fingers axis and yaw_deg about the vertical."""
    up = np.array([0.0, 0.0, 1.0])
    if palm_kind == 'UP':
        x = np.r_[np.asarray(palm[:2]) - PERSON_XY, 0.0]
        x /= np.linalg.norm(x)
        z = up
        R = np.column_stack([x, np.cross(z, x), z])
    else:
        z = np.r_[-np.asarray(palm[:2]), 0.0]
        z /= np.linalg.norm(z)
        y = -up
        R = np.column_stack([np.cross(y, z), y, z])
    return _rot(up, yaw_deg) @ R @ _rot(np.array([1.0, 0.0, 0.0]), tilt_deg)


def _rot(axis, deg):
    a = np.radians(deg)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k


def matrix_quat(R):
    """Rotation matrix -> quaternion (w, x, y, z)."""
    w = np.sqrt(max(1e-12, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    if w > 1e-3:
        return np.array([w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(max(1e-12, 1.0 + R[i, i] - R[j, j] - R[k, k])) * 2.0
    q = np.zeros(4)
    q[0], q[1 + i] = (R[k, j] - R[j, k]) / s, s / 4.0
    q[1 + j], q[1 + k] = (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s
    return q if q[0] >= 0 else -q


def quat_matrix(q):
    """Quaternion (w, x, y, z) -> rotation matrix."""
    w, x, y, z = q
    return _quat_matrix(x, y, z, w)


# ------------------------------------------------------------ ideal grasps (grasps:=oracle)
# Franka hand in the TCP frame (z approach, y closing, TCP 0.1034 m from the flange): finger pads z -0.045 - 0.009,
# housing between the flange and the pads, 0.2 m along the closing axis. Points sampled on the open gripper
PAD_CENTRE_M = 0.0185


DEPTHS_M = (PAD_CENTRE_M, 0.008, -0.002)


def _gripper_points():
    fingers = [(x, s * y, z) for x in (-0.009, 0.0, 0.009) for s in (-1, 1) for y in (0.043, 0.049)
               for z in np.linspace(-0.045, 0.009, 7)]
    body = [(x, y, z) for x in (-0.03, 0.0, 0.03) for y in np.linspace(-0.10, 0.10, 11) for z in (-0.10, -0.075, -0.05)]
    return np.array(fingers), np.array(body)


def _object_sdf(name, P):
    """object_distance for an (N, 3) array of points in the object frame."""
    best = np.full(len(P), np.inf)
    for kind, size, pos, quat, _ in OBJECTS[name]['parts']:
        q = (np.asarray(P) - pos) @ quat_matrix(quat)
        if kind == 'mesh':
            d = (q @ MESH_EQS[size[0]][:, :3].T + MESH_EQS[size[0]][:, 3]).max(1)
        elif kind == 'sphere':
            d = np.linalg.norm(q, axis=1) - size[0]
        elif kind == 'capsule':
            d = np.linalg.norm(q - np.c_[np.zeros((len(q), 2)), np.clip(q[:, 2], -size[1], size[1])], axis=1) - size[0]
        elif kind == 'cylinder':
            e = np.c_[np.linalg.norm(q[:, :2], axis=1) - size[0], np.abs(q[:, 2]) - size[1]]
            d = np.minimum(e.max(1), 0.0) + np.linalg.norm(np.maximum(e, 0.0), axis=1)
        else:
            e = np.abs(q) - size
            d = np.minimum(e.max(1), 0.0) + np.linalg.norm(np.maximum(e, 0.0), axis=1)
        best = np.minimum(best, d)
    return best


def _hand_sdf(posture, P):
    """Distance of the points (hand frame) from the hand surface: bones, palm box, forearm."""
    best = np.full(len(P), np.inf)
    for a, b, r in hand_capsules(posture):
        t = np.clip((P - a) @ (b - a) / ((b - a) @ (b - a)), 0.0, 1.0)
        best = np.minimum(best, np.linalg.norm(P - a - t[:, None] * (b - a), axis=1) - r)
    e = np.abs(P - PALM_BOX['pos']) - PALM_BOX['half']
    return np.minimum(best, np.minimum(e.max(1), 0.0) + np.linalg.norm(np.maximum(e, 0.0), axis=1))


def _grasp_centres(name):
    if name == 'ball':
        return [np.zeros(3)]
    if name in ('screwdriver', 'pen'):
        zs = (np.r_[np.linspace(-0.045, 0.045, 5), -0.13, -0.11, -0.09] if name == 'screwdriver'
              else np.linspace(-0.06, 0.06, 7))  # screwdriver: handle (mostly in the fist) and shaft
        return [np.array([0.0, 0.0, z]) for z in zs]
    return [np.array([0.050 * np.cos(a), 0.050 * np.sin(a), 0.028]) for a in np.radians(np.arange(0, 360, 30))]


def grasp_candidates(name, hand_gap_m=0.015, max_width_m=0.075):
    """Collision-free grasps of the object held in the hand, in the object frame: list of (TCP position, rotation,
    width, clearance). Pad centre on the object, object between the open pads (width <= max_width_m), open gripper
    >= 3 mm from the object outside the pads, the whole gripper >= hand_gap_m from the hand."""
    t_ho, R_ho = object_in_hand(name)
    posture = hand_posture(name)
    fingers, body = _gripper_points()
    k = np.arange(120) + 0.5
    phi, theta = np.arccos(1 - 2 * k / 120), np.pi * (1 + 5 ** 0.5) * k
    approaches = np.c_[np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)]
    line = np.array([(x, y, z) for x in (-0.004, 0.004) for y in np.arange(-0.04, 0.0401, 0.002)
                     for z in (-0.03, -0.0185, -0.007)])
    out = []
    for c in _grasp_centres(name):
        for a in approaches:
            y0 = np.cross(a, [1.0, 0.0, 0.0] if abs(a[0]) < 0.9 else [0.0, 1.0, 0.0])
            y0 /= np.linalg.norm(y0)
            for roll in np.radians(np.arange(0, 180, 15)):
                y = np.cos(roll) * y0 + np.sin(roll) * np.cross(a, y0)
                R = np.column_stack([np.cross(y, a), y, a])
                for depth in DEPTHS_M:  # the centre between the pads, or nearer the fingertips (large objects)
                    tcp = c + depth * a
                    inside = line[_object_sdf(name, tcp + line @ R.T) < 0.0]
                    if not len(inside):
                        continue
                    width = inside[:, 1].max() - inside[:, 1].min() + 0.002
                    if width > max_width_m or abs(inside[:, 1].max() + inside[:, 1].min()) > 0.01:
                        continue
                    if (_object_sdf(name, tcp + fingers @ R.T).min() < 0.003
                            or _object_sdf(name, tcp + body @ R.T).min() < 0.005):
                        continue
                    clear = _hand_sdf(posture, (np.vstack([fingers, body]) @ R.T + tcp) @ R_ho.T + t_ho).min()
                    if clear >= hand_gap_m:
                        out.append((tcp, R, float(width), float(clear)))
                        break
    return out



# 10/11/2026 night: real scanned objects (meshes, mesh_objects.py) asked with GRASP_SIM_MESHES; nothing changes without it
MESH_VERTS, MESH_EQS, MESH_KEYS = {}, {}, []
if os.environ.get('GRASP_SIM_MESHES'):
    import importlib.util as _ilu
    import sys as _sys
    _spec = _ilu.spec_from_file_location('mesh_objects', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mesh_objects.py'))
    mesh_objects = _ilu.module_from_spec(_spec)
    _spec.loader.exec_module(mesh_objects)
    MESH_DIR = mesh_objects.MESH_DIR
    mesh_objects.register(_sys.modules[__name__], os.environ['GRASP_SIM_MESHES'])
