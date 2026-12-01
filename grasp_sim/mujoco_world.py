#!/usr/bin/env python3
"""MuJoCo world of the grasp simulation: FR3 with the Franka hand, the user's hand, the objects of the bags, the D455
and the D405 (scene.py). The user, the perception and the metrics are in grasp_sim.py, the same for Isaac Sim.

  robot    franka_sim/assets/franka_fr3 (vendor masses and inertias) with sliding fingers. qddot_nom of the grasp
           executor -> qddot_to_torque (tau_ff = M(q) qddot + c(q, qdot)) + rt_torque_controller (its defaults:
           qdot_des, q_des integrated from qddot, tau = tau_ff + Kp (q_des - q) + Kd (qdot_des - qdot), e_max, p_max)
           + gravity (the Franka firmware); joint damping and friction of the model are not compensated, as on the
           robot. No command for 0.1 s (accel_timeout): brakes
  gripper  /grasp_sim/gripper (Bool, True = close): 40 N per finger at 0.1 m/s, as gripper_controller.yaml
  user     mocap hand at /grasp_sim/hand_target (one body per posture, the others parked); /grasp_sim/held names the
           object in the hand ('' = let go): held, it follows the hand (no contacts hand-object); let go, physics only.
           The hand collides with the robot. /grasp_sim/place (PoseStamped, frame_id = object): that object at that
           pose, at rest. /grasp_sim/park (Empty): the objects not in the hand back out of the
           scene (the person picks up what fell on the table)
  contacts robot links against anything else (hand, table, objects) above 1 N in the log, once per pair every 5 s
  cameras  30 Hz (sim time): D455 and D405 colour (rgb8) + aligned depth (16UC1, noise ~z^2, range), camera_info;
           /d405/d405/object_mask (mono8, the held object's visible pixels)
  output   /clock (500 Hz), joint states on /NS_1/joint_states and /NS_1/franka/joint_states (250 Hz), /tf
           base -> grasp_sim_object, base -> grasp_sim_hand
Paced to real time (slower when the computer is: everything runs on /clock). Window: viewer:=true and a display.
"""

import array
import os
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, WrenchStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Empty, Float64MultiArray, Header, String
from tf2_msgs.msg import TFMessage

import scene

FR3_XML = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'franka_sim', 'assets', 'franka_fr3',
                       'fr3.xml')
# 1/12/2026 (gemello FR3 per il PC del lab): passo della fisica dalla variabile d'ambiente, default 1 ms = 1 kHz come il ciclo
# libfranka (controllore in coppia a 1000 Hz, franka_bringup/config/controllers.yaml update_rate). Prima: 2 ms (500 Hz).
DT = float(os.environ.get('GRASP_SIM_DT', '0.001'))
CAMERA_DT = 1.0 / 30.0
JOINT_STATE_EVERY = int(os.environ.get('GRASP_SIM_JS_EVERY', '1'))  # 1/12: 1 = joint states a ogni passo (1 kHz con DT 1 ms)  # physics steps (2 ms each): 2 = 250 Hz; 13/11: 1 = 500 Hz for the
# motion CSVs of franka_replay.sh (the real FR3 publishes 1 kHz; 1 kHz here would need a 1 ms physics step: ~0.5 x real time)
COMMAND_TIMEOUT_S, BRAKE_S = 0.1, 0.2
KP = np.array([120.0, 120.0, 120.0, 100.0, 40.0, 40.0, 20.0])  # rt_torque_controller.cpp defaults
KD = np.array([30.0, 30.0, 30.0, 25.0, 10.0, 10.0, 5.0])
E_MAX, P_MAX = 1.0, 0.15
TORQUE_LIMIT = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0])
# 15/11/2026 (the user: the FR3 twin must be as faithful as the KUKA one): the real FR3 joint logs at 1 kHz (bag cbf_new 8/10) peak at
# 1.15-1.75 rad/s, the twin's FR3 reached 13.8 rad/s on joint 6: the twin lacked what the real chain has between qddot and the motors.
# GRASP_SIM_FR3_LIMITS=1 adds, with the defaults of franka_rt_controllers/src/rt_torque_controller.cpp: (1) the velocity ceiling/floor
# on the integrated reference, the FR3 firmware's position-based envelope (qdot_max, velocity_q_ref_*, deceleration_limit,
# velocity_offset) x qdot_margin 0.95; (2) the smoothstep fade of the feedforward torque within ff_fade_band 0.25 rad/s of the
# envelope, in the direction it pushes; (3) the firmware reflex: a joint past qdot_max (or outside its envelope) -> the robot stops
# ('joint_velocity_violation'): the arm brakes and the event goes out on /grasp_sim/reflex (the trial fails, as on the real robot)
FR3_LIMITS = os.environ.get('GRASP_SIM_FR3_LIMITS', '0') == '1'
# 1/12/2026 (the user: "exactly the FR3 at 1 kHz"): what the real chain has between the controller and the joints and the twin did not:
# (1) franka_hardware/src/robot.cpp writeOnceJointEfforts: franka::limitRate(kMaxTorqueRate = 1000 Nm/s, tau_J, tau_J_d) on the command
# (the user torque, gravity excluded: the firmware adds it), torque_command_rate_limiter_active_ true by default (robot.hpp);
# (2) libfranka's 1 kHz loop: the command computed on the state of cycle k is applied at cycle k+1 (1 ms). GRASP_SIM_FR3_IO=0: before.
FR3_IO = os.environ.get('GRASP_SIM_FR3_IO', '1') == '1'
MAX_TORQUE_RATE = 1000.0 - 1e-3   # libfranka rate_limiting.h kMaxTorqueRate
QDOT_MAX = np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26])
Q_REF_HI = np.array([2.75010, 1.79180, 2.90650, -0.14580, 2.81010, 4.52050, 3.01960])
Q_REF_LO = np.array([-2.75010, -1.79180, -2.90650, -3.04810, -2.81010, 0.54092, -3.01960])
DECEL = np.array([6.0, 2.585, 3.5, 4.0, 17.0, 5.5, 17.0])
V_OFF = np.array([0.30, 0.20, 0.20, 0.30, 0.35, 0.35, 0.35])
QDOT_MARGIN, FF_FADE = 0.95, 0.25
# measurement noise of the real FR3 joint states (cbf_new bag, 12 still stretches, 1 kHz): position (joint 4 capped: its 317 urad was
# the controller's micro-motion, not noise) and velocity
JS_Q_STD = np.array([59.8, 38.2, 84.8, 120.0, 58.1, 118.7, 10.2]) * 1e-6
JS_DQ_STD = np.array([1.30, 1.10, 1.47, 1.54, 1.31, 1.62, 1.52]) * 1e-3


def qdot_envelope(q, margin=QDOT_MARGIN):
    up = -V_OFF + np.sqrt(np.maximum(0.0, 2.0 * DECEL * (Q_REF_HI - q)))
    lo = -V_OFF + np.sqrt(np.maximum(0.0, 2.0 * DECEL * (q - Q_REF_LO)))
    return -margin * np.minimum(QDOT_MAX, np.maximum(0.0, lo)), margin * np.minimum(QDOT_MAX, np.maximum(0.0, up))
PARK = np.array([3.0, 0.0, scene.FLOOR_Z + 0.1])  # behind the main camera (x 1.7, looking at -x)
GEOM = {'sphere': mujoco.mjtGeom.mjGEOM_SPHERE, 'cylinder': mujoco.mjtGeom.mjGEOM_CYLINDER,
        'capsule': mujoco.mjtGeom.mjGEOM_CAPSULE, 'box': mujoco.mjtGeom.mjGEOM_BOX}
# finger - object contacts: MuJoCo's soft contact scales with the effective mass, and a 29 g finger pushed with 40 N
# sank 1.8 cm into the ball (28/10: 7 cm ball held at 3.5 cm opening). Stiffest stable time constant (2 dt) and the
# reflected inertia of the geared finger drive: < 1 mm
STIFF_S, FINGER_ARMATURE = 0.004, 1.0  # 1/12: 4 ms fissi (= 2 dt del vecchio passo da 2 ms): stesso contatto a 1 kHz
ROBOT, HAND = 3, 2             # contype / conaffinity bits: robot-hand and robot-objects collide, hand-objects not


def volume(kind, size):
    if kind == 'mesh':  # real scanned objects (scene / mesh_objects.py): the mass split equally over the convex parts
        return 1.0
    if kind == 'sphere':
        return 4.0 / 3.0 * np.pi * size[0] ** 3
    if kind == 'cylinder':
        return np.pi * size[0] ** 2 * 2.0 * size[1]
    if kind == 'capsule':
        return np.pi * size[0] ** 2 * (2.0 * size[1] + 4.0 / 3.0 * size[0])
    return 8.0 * np.prod(size)


def build_model():
    spec = mujoco.MjSpec.from_file(FR3_XML)
    for element in [*spec.actuators, *spec.keys]:  # torque from qddot; the keyframe holds the deleted actuators
        spec.delete(element)
    spec.option.timestep = DT
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC  # grasps: elliptic cone, impratio 10 (MuJoCo docs)
    spec.option.impratio = 10.0
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 720  # D455 frames
    for geom in spec.geoms:
        if geom.name.endswith('_collision'):
            geom.contype = geom.conaffinity = ROBOT
            if 'finger' in geom.name:
                geom.condim, geom.friction, geom.solref = 4, [1.0, 0.01, 0.0001], [STIFF_S, 1.0]
    # fingers at the hand origin of the URDF, sliding along +-y of the hand (fr3_finger_joint1 / 2)
    for name, joint in (('fr3_leftfinger', scene.FINGERS[0]), ('fr3_rightfinger', scene.FINGERS[1])):
        body = spec.body(name)
        body.pos = [0.0, 0.0, 0.0584]
        body.add_joint(name=joint, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0.0, 1.0, 0.0],
                       range=[0.0, scene.FINGER_OPEN_M], limited=mujoco.mjtLimited.mjLIMITED_TRUE,
                       damping=2.0, armature=FINGER_ARMATURE, frictionloss=0.0)

    # cameras: MuJoCo looks along -z with y up, the optical frame along z with y down
    flip = np.diag([1.0, -1.0, -1.0])
    for name, c in scene.CAMERAS.items():
        R, t = c['pose']
        w, h, K = scene.camera_info(name)
        parent = spec.worldbody if c['parent'] == 'base' else spec.body('fr3_link7')
        pos = t if c['parent'] == 'base' else scene.LINK8_IN_LINK7 + t
        parent.add_camera(name=name, pos=pos, quat=scene.matrix_quat(R @ flip),
                          fovy=float(np.degrees(2.0 * np.arctan(h / 2.0 / K[1, 1]))))

    world = spec.worldbody
    world.add_light(pos=[0.6, 0.0, 2.5], dir=[0.0, 0.0, -1.0], diffuse=[0.6, 0.6, 0.6], castshadow=False)
    world.add_light(pos=[1.6, -0.6, 1.8], dir=[-0.6, 0.3, -0.7], diffuse=[0.4, 0.4, 0.4], castshadow=False)
    world.add_geom(name='table', type=mujoco.mjtGeom.mjGEOM_BOX, size=scene.TABLE['half'], pos=scene.TABLE['pos'],
                   rgba=[0.90, 0.90, 0.88, 1.0])
    world.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[4.0, 4.0, 0.1],
                   pos=[0.0, 0.0, scene.FLOOR_Z], rgba=[0.55, 0.55, 0.52, 1.0])

    # objects textured (checker + random marks, tinted with the object colour): plain colours gave the D405 optical
    # flow of the grasp pose node nothing to track (sim 28-29/10: 14 % of the object tracks against 81 % on the real
    # bag, grasps dragged ~10 cm by wrong flow)
    spec.add_texture(name='object_texture', type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, width=128, height=128, rgb1=[1.0, 1.0, 1.0],
                     rgb2=[0.6, 0.6, 0.6], mark=mujoco.mjtMark.mjMARK_RANDOM, random=0.2, markrgb=[0.15, 0.15, 0.15])
    if scene.MESH_KEYS:
        spec.add_texture(name='object_cube_texture', type=mujoco.mjtTexture.mjTEXTURE_CUBE,
                         builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, width=128, height=128, rgb1=[1.0, 1.0, 1.0],
                         rgb2=[0.6, 0.6, 0.6], mark=mujoco.mjtMark.mjMARK_RANDOM, random=0.2, markrgb=[0.15, 0.15, 0.15])
    for i, (name, o) in enumerate(scene.OBJECTS.items()):
        material = spec.add_material(name=f'{name}_material', rgba=list(o['parts'][0][4]), texrepeat=[3.0, 3.0],
                                     texuniform=True)
        material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'object_texture'
        body = world.add_body(name=name, pos=PARK + [0.0, 0.3 * i, 0.0])
        body.add_freejoint(name=name)
        total = sum(volume(kind, size) for kind, size, *_ in o['parts'])
        for j, (kind, size, pos, quat, rgba) in enumerate(o['parts']):
            if kind == 'mesh':  # no texture coordinates: the cube texture
                if j == 0:
                    cube = spec.add_material(name=f'{name}_cube', rgba=list(rgba))
                    cube.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'object_cube_texture'
                spec.add_mesh(name=f'{name}_mesh{j}', file=os.path.join(scene.MESH_DIR, size[0]))
                body.add_geom(name=f'{name}_{j}', type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f'{name}_mesh{j}', pos=pos, quat=quat,
                              material=f'{name}_cube', mass=o['mass'] / total, condim=4, friction=[1.0, 0.01, 0.0001],
                              solref=[STIFF_S, 1.0])
                continue
            body.add_geom(name=f'{name}_{j}', type=GEOM[kind], size=list(size) + [0.0] * (3 - len(size)), pos=pos,
                          quat=quat, material=f'{name}_material', mass=o['mass'] * volume(kind, size) / total, condim=4,
                          friction=[1.0, 0.01, 0.0001], solref=[STIFF_S, 1.0])

    for i, posture in enumerate(scene.POSTURES):
        body = world.add_body(name='hand_' + posture, mocap=True, pos=PARK + [0.0, -0.5 - 0.5 * i, -1.0])  # under the floor
        body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=scene.PALM_BOX['half'], pos=scene.PALM_BOX['pos'],
                      rgba=scene.SKIN, contype=HAND, conaffinity=HAND)
        for a, b, r in scene.hand_capsules(posture):
            body.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[*a, *b], size=[r, 0.0, 0.0], rgba=scene.SKIN,
                          contype=HAND, conaffinity=HAND)
    # the giver's whole body, visual only (no contacts: the physics of the hand-over is the hand's): standing at the table's
    # -y side, facing the robot; the upper arm joins the shoulder to the elbow of the hand's forearm at every step
    person = world.add_body(name='person', mocap=True, pos=PARK + [0.0, 0.0, -2.0])
    for kind, size, pos, rgba in scene.PERSON_PARTS:
        person.add_geom(type=GEOM[kind], size=list(size) + [0.0] * (3 - len(size)), pos=pos, rgba=rgba, contype=0,
                        conaffinity=0)
    arm = world.add_body(name='upper_arm', mocap=True, pos=PARK + [0.0, 0.0, -2.0])
    arm.add_geom(name='upper_arm', type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.042, 0.15, 0.0], rgba=scene.SHIRT, contype=0,
                 conaffinity=0)
    return spec.compile()


class World(Node):

    def __init__(self, model, data):
        super().__init__('grasp_sim_world')
        self.m, self.d = model, data
        joint = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)
        self.arm_q = np.array([model.jnt_qposadr[joint(n)] for n in scene.JOINTS])
        self.arm_v = np.array([model.jnt_dofadr[joint(n)] for n in scene.JOINTS])
        self.finger_q = np.array([model.jnt_qposadr[joint(n)] for n in scene.FINGERS])
        self.finger_v = np.array([model.jnt_dofadr[joint(n)] for n in scene.FINGERS])
        self.obj_q = {n: model.jnt_qposadr[joint(n)] for n in scene.OBJECTS}
        self.obj_v = {n: model.jnt_dofadr[joint(n)] for n in scene.OBJECTS}
        body = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n)
        self.obj_geoms = {n: np.flatnonzero(model.geom_bodyid == body(n)) for n in scene.OBJECTS}
        self.mocap = {p: model.body_mocapid[body('hand_' + p)] for p in scene.POSTURES}
        self.person_mocap, self.arm_mocap = model.body_mocapid[body('person')], model.body_mocapid[body('upper_arm')]
        self.arm_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'upper_arm')
        self.park = {p: data.mocap_pos[i].copy() for p, i in self.mocap.items()}
        self.grip = {n: scene.object_in_hand(n) for n in scene.OBJECTS}

        data.qpos[self.arm_q] = scene.Q_HOME
        data.qpos[self.finger_q] = scene.FINGER_OPEN_M
        mujoco.mj_forward(model, data)
        self.q0 = data.qpos[self.arm_q].copy()
        self.q_des, self.qd_des = self.q0.copy(), np.zeros(7)
        self.M = np.zeros((model.nv, model.nv))

        self.lock = threading.Lock()
        self.qddot, self.qddot_t = None, None
        self.close, self.finger_ref = False, scene.FINGER_OPEN_M
        self.hand = None                 # (position, rotation) of the hand frame
        self.held, self.attached = '', ''
        self.last_object = None
        self.rng = np.random.default_rng(0)
        self.noise = {name: scene.DepthNoise(name, self.rng) for name in scene.CAMERAS}

        self.create_subscription(Float64MultiArray, '/NS_1/qddot_nom', self.on_qddot, 10)
        self.create_subscription(PoseStamped, '/grasp_sim/hand_target', self.on_hand, 10)
        self.create_subscription(String, '/grasp_sim/held', lambda m: setattr(self, 'held', m.data), 10)
        self.create_subscription(Bool, '/grasp_sim/gripper', lambda m: setattr(self, 'close', m.data), 10)
        self.create_subscription(Empty, '/grasp_sim/park', lambda m: setattr(self, 'park_request', True), 10)
        self.park_request = False
        # /grasp_sim/arm_home (10/11): the arm put back at the start pose, at rest. Only for the scenario when the executor is
        # blocked (arm jammed against the table after a collision): the rest of an unattended run stays valid, the trial is marked
        self.arm_home_request = False
        self.create_subscription(Empty, '/grasp_sim/arm_home', lambda m: setattr(self, 'arm_home_request', True), 10)
        # /grasp_sim/place: the object named in frame_id put at that pose, at rest (scenario mode table)
        self.place_request, self.pinned = None, None
        self.create_subscription(PoseStamped, '/grasp_sim/place', lambda m: setattr(self, 'place_request', m), 10)
        self.parked = {n: data.qpos[a:a + 7].copy() for n, a in self.obj_q.items()}
        self.robot_bodies = {i for i in range(model.nbody) if model.body(i).name.startswith('fr3')}
        self.contact_logged = {}
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.reflex_pub = self.create_publisher(String, '/grasp_sim/reflex', 10)   # 15/11: FR3 firmware reflex events
        self.reflex = False
        self.js_pubs = [self.create_publisher(JointState, t, 10) for t in ('/NS_1/joint_states',
                                                                          '/NS_1/franka/joint_states')]
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.cam_pubs = {name: {k: self.create_publisher(typ, c['ns'] + topic, 5) for k, typ, topic in (
            ('rgb', Image, '/color/image_raw'), ('depth', Image, '/aligned_depth_to_color/image_raw'),
            ('info', CameraInfo, '/color/camera_info'), ('dinfo', CameraInfo, '/aligned_depth_to_color/camera_info'))}
            for name, c in scene.CAMERAS.items()}
        self.mask_pub = self.create_publisher(Image, '/d405/d405/object_mask', 5)
        # contact force on the robot (hand, fingers, links) in the base frame, as O_F_ext_hat_K of the real robot
        # (franka_robot_state_broadcaster external_wrench_in_base_frame): the executor's contact check
        self.wrench_pub = self.create_publisher(
            WrenchStamped, '/franka_robot_state_broadcaster/external_wrench_in_base_frame', 10)

    # ------------------------------------------------------------ inputs (ROS thread)
    def on_qddot(self, msg):
        if len(msg.data) >= 7:
            with self.lock:
                self.qddot, self.qddot_t = np.array(msg.data[:7]), self.d.time

    def on_hand(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        with self.lock:
            self.hand = (np.array([p.x, p.y, p.z]), scene.quat_matrix((q.w, q.x, q.y, q.z)))

    # ------------------------------------------------------------ physics step
    def gravity(self):
        """The arm's gravity torque at the present q (what the FR3 firmware adds to the command): sum of J_com^T m g over the bodies."""
        m, d = self.m, self.d
        if not hasattr(self, '_jacp'):
            self._jacp = np.zeros((3, m.nv))
        out = np.zeros(m.nv)
        for b in range(1, m.nbody):
            if m.body_mass[b] <= 0.0:
                continue
            mujoco.mj_jac(m, d, self._jacp, None, d.xipos[b], b)
            out -= self._jacp.T @ (m.body_mass[b] * m.opt.gravity)
        return out[self.arm_v]

    def control(self):
        m, d = self.m, self.d
        with self.lock:
            qddot, qddot_t, hand, held = self.qddot, self.qddot_t, self.hand, self.held
        q, qd = d.qpos[self.arm_q], d.qvel[self.arm_v]
        fresh = qddot is not None and d.time - qddot_t <= COMMAND_TIMEOUT_S
        if qddot is None:                                  # before the executor: hold the start pose
            a = 400.0 * (self.q0 - q) - 40.0 * qd
        elif not fresh:                                    # accel_timeout of rt_torque_controller
            a = -qd / BRAKE_S
        else:
            a = qddot
        if FR3_LIMITS:
            lo_f, hi_f = qdot_envelope(q, 1.0)
            if not getattr(self, 'reflex', False) and (np.any(np.abs(qd) > QDOT_MAX) or np.any(qd > hi_f + 1e-3) or np.any(qd < lo_f - 1e-3)):
                self.reflex = True   # the firmware stops the robot (joint_velocity_violation)
                # 15/11: the joint that violates (beyond qdot_max, or outside its position-dependent envelope), with its position
                viol = np.maximum(np.maximum(np.abs(qd) - QDOT_MAX, qd - hi_f), lo_f - qd)
                j = int(np.argmax(viol))
                why = 'qdot_max' if abs(qd[j]) > QDOT_MAX[j] else ('envelope near the upper limit' if qd[j] > hi_f[j] else 'envelope near the lower limit')
                self.get_logger().warn(f'REFLEX joint_velocity_violation: joint {j + 1} at {qd[j]:+.2f} rad/s ({why}: allowed '
                                       f'{lo_f[j]:+.2f}..{hi_f[j]:+.2f}, q {q[j]:+.3f} in {Q_REF_LO[j]:+.3f}..{Q_REF_HI[j]:+.3f})')
                if getattr(self, 'reflex_pub', None) is not None:
                    self.reflex_pub.publish(String(data=f'joint {j + 1} {qd[j]:+.2f} rad/s'))
            if getattr(self, 'reflex', False):
                a, fresh = -qd / BRAKE_S, False
        if fresh:  # rt_torque_controller: velocity and position references integrated from qddot, clamped
            self.qd_des = self.qd_des + a * DT
            if FR3_LIMITS:
                lo, hi = qdot_envelope(q)
                self.qd_des = np.clip(self.qd_des, lo, hi)
            self.qd_des = np.clip(self.qd_des, qd - E_MAX, qd + E_MAX)
            self.q_des = np.clip(self.q_des + self.qd_des * DT, q - P_MAX, q + P_MAX)
        else:
            self.qd_des, self.q_des = qd.copy(), q.copy()
        mujoco.mj_fullM(m, self.M, d.qM)
        tau_ff = self.M[np.ix_(self.arm_v, self.arm_v)] @ a
        if FR3_LIMITS:   # ffScale: the feedforward fades near the envelope in the direction it pushes (braking passes in full)
            lo, hi = qdot_envelope(q)
            margin = np.where(tau_ff > 0.0, hi - qd, qd - lo)
            x = np.clip(margin / FF_FADE, 0.0, 1.0)
            tau_ff = tau_ff * np.where(tau_ff == 0.0, 1.0, x * x * (3.0 - 2.0 * x))
        tau = (tau_ff + d.qfrc_bias[self.arm_v]
               + KP * (self.q_des - q) + KD * (self.qd_des - qd))
        if FR3_IO:
            g = self.gravity()
            user = np.clip(tau - g, -TORQUE_LIMIT, TORQUE_LIMIT)          # tau_J_d: what the controller sends (gravity: firmware)
            prev = getattr(self, 'tau_user_prev', None)
            if prev is not None:                                          # franka::limitRate(kMaxTorqueRate, tau_J, tau_J_d)
                user = np.clip(user, prev - MAX_TORQUE_RATE * DT, prev + MAX_TORQUE_RATE * DT)
            self.tau_user_prev = user
            applied = getattr(self, 'tau_applied_next', None)               # computed on the previous cycle's state: 1 ms later
            self.tau_applied_next = user
            tau = (applied if applied is not None else user) + g
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[self.arm_v] = np.clip(tau, -TORQUE_LIMIT, TORQUE_LIMIT) if not FR3_IO else tau

        target = 0.0 if self.close else scene.FINGER_OPEN_M
        self.finger_ref += np.clip(target - self.finger_ref, -scene.GRIPPER_SPEED_M_S * DT, scene.GRIPPER_SPEED_M_S * DT)
        f = 2000.0 * (self.finger_ref - d.qpos[self.finger_q]) - 40.0 * d.qvel[self.finger_v]
        d.qfrc_applied[self.finger_v] = np.clip(f, -scene.GRASP_FORCE_N, scene.GRASP_FORCE_N)

        posture = scene.hand_posture(held) if held else (scene.hand_posture(self.last_object)
                                                         if self.last_object else 'cup')
        for p, i in self.mocap.items():
            if p == posture and hand is not None:
                d.mocap_pos[i], d.mocap_quat[i] = hand[0], scene.matrix_quat(hand[1])
            else:
                d.mocap_pos[i] = self.park[p]
        if hand is not None:
            self.place_person(hand)
        self.attached = held if hand is not None else ''
        if self.arm_home_request:
            self.arm_home_request = False
            d.qpos[self.arm_q], d.qvel[self.arm_v] = self.q0, 0.0
            self.q_des, self.qd_des = self.q0.copy(), np.zeros(len(self.arm_v))
            self.reflex = False   # 15/11: a new trial, the robot recovered (as after an error recovery)
        if self.park_request:
            self.park_request = False
            for n, a in self.obj_q.items():
                if n != self.attached:
                    d.qpos[a:a + 7], d.qvel[self.obj_v[n]:self.obj_v[n] + 6] = self.parked[n], 0.0
        if self.place_request is not None:
            msg, self.place_request = self.place_request, None
            n = msg.header.frame_id
            if n in self.obj_q and n != self.attached:
                a, v = self.obj_q[n], self.obj_v[n]
                q, x = msg.pose.orientation, msg.pose.position
                d.qpos[a:a + 3], d.qpos[a + 3:a + 7] = (x.x, x.y, x.z), (q.w, q.x, q.y, q.z)
                d.qvel[v:v + 6] = 0.0
                self.last_object = n
                # held at rest there until the gripper closes (a lying cylinder rolls off the table at the first
                # touch in MuJoCo; a real screwdriver or pen does not): then physics only
                self.pinned = (n, d.qpos[a:a + 7].copy())
        if self.pinned is not None:
            if self.close or self.pinned[0] == self.attached:
                self.pinned = None
            else:
                a, v = self.obj_q[self.pinned[0]], self.obj_v[self.pinned[0]]
                d.qpos[a:a + 7], d.qvel[v:v + 6] = self.pinned[1], 0.0
        if self.attached:  # held: placed in the hand at every step
            self.last_object = held
            p, R = self.grip[held]
            a, v = self.obj_q[held], self.obj_v[held]
            d.qpos[a:a + 3] = hand[0] + hand[1] @ p
            d.qpos[a + 3:a + 7] = scene.matrix_quat(hand[1] @ R)
            d.qvel[v:v + 6] = 0.0

    def place_person(self, hand):
        """The giver's body (visual): torso at the table's -y side in line with the hand, the upper arm from the shoulder to the
        elbow of the hand's forearm."""
        d, m = self.d, self.m
        origin = np.array([hand[0][0] + scene.PERSON_DX, scene.PERSON_Y, 0.0])
        d.mocap_pos[self.person_mocap], d.mocap_quat[self.person_mocap] = origin, (1.0, 0.0, 0.0, 0.0)
        shoulder = origin + scene.PERSON_SHOULDER
        elbow = hand[0] + hand[1] @ np.asarray(scene.FOREARM['to'])
        v = elbow - shoulder
        n = max(np.linalg.norm(v), 1e-6)
        z = v / n
        x = np.cross([0.0, 1.0, 0.0], z) if abs(z[1]) < 0.9 else np.cross([1.0, 0.0, 0.0], z)
        x /= np.linalg.norm(x)
        d.mocap_pos[self.arm_mocap] = shoulder + 0.5 * v
        d.mocap_quat[self.arm_mocap] = scene.matrix_quat(np.column_stack([x, np.cross(z, x), z]))
        m.geom_size[self.arm_geom][1] = 0.5 * n

    def publish_wrench(self):
        m, d, force, total = self.m, self.d, np.zeros(6), np.zeros(3)
        for i in range(d.ncon):
            c = d.contact[i]
            robot1, robot2 = m.geom_bodyid[c.geom1] in self.robot_bodies, m.geom_bodyid[c.geom2] in self.robot_bodies
            if robot1 == robot2:
                continue
            mujoco.mj_contactForce(m, d, i, force)
            f = c.frame.reshape(3, 3).T @ force[:3]  # contact frame -> world (= base)
            total += f if robot2 else -f
        msg = WrenchStamped()
        msg.header.stamp, msg.header.frame_id = self.stamp(), 'base'
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, total)
        self.wrench_pub.publish(msg)

    def log_contacts(self):
        m, d, force = self.m, self.d, np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if (b1 in self.robot_bodies) == (b2 in self.robot_bodies):
                continue
            robot, other = (c.geom1, c.geom2) if b1 in self.robot_bodies else (c.geom2, c.geom1)
            mujoco.mj_contactForce(m, d, i, force)
            name = m.geom(other).name or m.body(m.geom_bodyid[other]).name
            key = (m.body(m.geom_bodyid[robot]).name, name)
            if force[0] > 1.0 and d.time - self.contact_logged.get(key, -np.inf) > 5.0:
                self.contact_logged[key] = d.time
                self.get_logger().warn(f'contact {key[0]} - {name}: {force[0]:.0f} N')

    # ------------------------------------------------------------ outputs
    def stamp(self):
        t = self.d.time
        return rclpy.time.Time(seconds=int(t), nanoseconds=int(round((t - int(t)) * 1e9))).to_msg()

    def publish_state(self):
        d, stamp = self.d, self.stamp()
        js = JointState(name=[*scene.JOINTS, *scene.FINGERS])
        js.header.stamp = stamp
        qa, va = d.qpos[self.arm_q].copy(), d.qvel[self.arm_v].copy()
        if FR3_LIMITS:   # 15/11: the real joint states are not exact (cbf_new bag): their noise
            rng = getattr(self, '_js_rng', None) or np.random.default_rng(0)
            self._js_rng = rng
            qa, va = qa + rng.normal(0.0, JS_Q_STD), va + rng.normal(0.0, JS_DQ_STD)
        js.position = [*map(float, qa), *map(float, d.qpos[self.finger_q])]
        js.velocity = [*map(float, va), *map(float, d.qvel[self.finger_v])]
        js.effort = [*map(float, d.qfrc_applied[self.arm_v]), *map(float, d.qfrc_applied[self.finger_v])]
        for pub in self.js_pubs:
            pub.publish(js)

    def publish_tf(self):
        d, stamp, out = self.d, self.stamp(), TFMessage()
        frames = []
        if self.last_object:
            a = self.obj_q[self.last_object]
            frames.append(('grasp_sim_object', d.qpos[a:a + 3], d.qpos[a + 3:a + 7]))
        if self.hand is not None:
            frames.append(('grasp_sim_hand', self.hand[0], scene.matrix_quat(self.hand[1])))
        for child, p, q in frames:
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'base', child
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, p)
            tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = \
                map(float, q)
            out.transforms.append(tf)
        if out.transforms:
            self.tf_pub.publish(out)

    def publish_cameras(self, renderers):
        stamp = self.stamp()
        for name, c in scene.CAMERAS.items():
            r, (w, h, K) = renderers[name], scene.camera_info(name)
            r.update_scene(self.d, camera=name)
            rgb = r.render()
            r.enable_depth_rendering()
            r.update_scene(self.d, camera=name)
            depth = self.noise[name](r.render())
            r.disable_depth_rendering()
            pubs = self.cam_pubs[name]
            header = lambda: Header(stamp=stamp, frame_id=c['frame'])
            pubs['rgb'].publish(Image(header=header(), height=h, width=w, encoding='rgb8', step=3 * w,
                                      data=array.array('B', rgb.tobytes())))
            mm = np.clip(np.round(depth * 1000.0), 0, 65535).astype(np.uint16)
            pubs['depth'].publish(Image(header=header(), height=h, width=w, encoding='16UC1', step=2 * w,
                                        data=array.array('B', mm.tobytes())))
            info = CameraInfo(header=header(), height=h, width=w, distortion_model='plumb_bob', d=[0.0] * 5,
                              k=list(map(float, K.ravel())), r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                              p=[K[0, 0], 0.0, K[0, 2], 0.0, 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 0.0, 1.0, 0.0])
            pubs['info'].publish(info)
            pubs['dinfo'].publish(info)
            if name == 'd405':
                rs = renderers.get('d405_seg', r)
                rs.enable_segmentation_rendering()
                rs.update_scene(self.d, camera=name)
                seg = rs.render()
                rs.disable_segmentation_rendering()
                lut = np.zeros(self.m.ngeom + 1, bool)  # geom id + 1 -> of the object (-1: background)
                lut[self.obj_geoms.get(self.attached or self.last_object or '', np.zeros(0, int)) + 1] = True
                mask = (lut[seg[..., 0] + 1] & (seg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM))).astype(np.uint8) * 255
                self.mask_pub.publish(Image(header=header(), height=h, width=w, encoding='mono8', step=w,
                                            data=array.array('B', mask.tobytes())))


def main():
    rclpy.init()
    model = build_model()
    data = mujoco.MjData(model)
    world = World(model, data)
    executor = SingleThreadedExecutor()
    executor.add_node(world)
    threading.Thread(target=executor.spin, daemon=True).start()
    world.declare_parameter('viewer', True)
    viewer = (mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
              if world.get_parameter('viewer').value and os.environ.get('DISPLAY') else None)
    if viewer is not None:
        viewer.cam.lookat[:], viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = (0.45, -0.1, 0.2), 1.6, \
            -140.0, -20.0
    renderers = {name: mujoco.Renderer(model, c['size'][1], c['size'][0]) for name, c in scene.CAMERAS.items()}
    if model.ngeom > 254:
        # 11/11: the off-screen buffer is multisampled, also for the segmentation image: at an edge the ids of two geoms are
        # blended. Above 255 geoms (scanned objects, 826 geoms) the blend of the two colour channels is an id that does not
        # exist and mujoco.Renderer raises IndexError (run md1_s0 died at trial 3). The mask is rendered without multisampling.
        samples, model.vis.quality.offsamples = model.vis.quality.offsamples, 0
        renderers['d405_seg'] = mujoco.Renderer(model, scene.CAMERAS['d405']['size'][1], scene.CAMERAS['d405']['size'][0])
        model.vis.quality.offsamples = samples
    world.get_logger().info('MuJoCo world ready (FR3, D455, D405, ' + ', '.join(scene.OBJECTS) + ')')

    wall0, step, next_camera = time.perf_counter(), 0, 0.0
    try:
        while rclpy.ok() and (viewer is None or viewer.is_running()):
            world.control()
            mujoco.mj_step(model, data)
            step += 1
            world.clock_pub.publish(Clock(clock=world.stamp()))
            if step % JOINT_STATE_EVERY == 0:
                world.publish_state()
            if data.time >= next_camera:
                next_camera += CAMERA_DT
                world.publish_cameras(renderers)
                world.publish_tf()
                world.publish_wrench()
                world.log_contacts()
                if viewer is not None:
                    viewer.sync()
            if step % int(round(10.0 / DT)) == 0:  # every 10 s of simulation
                world.get_logger().info(f'real-time factor {data.time / (time.perf_counter() - wall0):.2f}')
            ahead = data.time - (time.perf_counter() - wall0)
            if ahead > 0.001:
                time.sleep(ahead)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for r in renderers.values():
            r.close()
        if viewer is not None:
            viewer.close()
        world.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
