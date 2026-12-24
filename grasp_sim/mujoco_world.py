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
import sys
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np
import os as _os_fm, sys as _sys_fm
_sys_fm.path.insert(0, _os_fm.path.dirname(_os_fm.path.dirname(_os_fm.path.abspath(__file__))) if 'human' in __file__ else _os_fm.path.dirname(_os_fm.path.abspath(__file__)))
from fastmath import fcross, fnorm  # noqa: E402  9/12: fast 3-vector cross / norm (fastmath.py)
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, WrenchStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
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
COMPACT = os.environ.get('GRASP_SIM_COMPACT') == '1'
# 13/12/2026: the external wrench's rate. The real franka_robot_state_broadcaster publishes at the controller's rate (1 kHz); here
# with the TF at 30 Hz unless GRASP_SIM_WRENCH_HZ asks more (the robot-to-human release reacts to a pull within a few ms)
WRENCH_DT = 1.0 / float(os.environ.get('GRASP_SIM_WRENCH_HZ', '30'))
# 24/12/2026 GRASP_SIM_TAU_LINK=1: the arm's effort in /joint_states is the torque after the gearbox, as the FR3 publishes (tau_J of its joint
# sensors: franka_hardware_interface.cpp). By default it is the motor's, with the joint friction (1.1 Nm) in it: at rest the friction
# unloads slowly and the release by the joint torques read up to 15 N with nobody touching the robot (R5P: opened in 9 of 9 without a take)
TAU_LINK = os.environ.get('GRASP_SIM_TAU_LINK', '0') == '1'
JOINT_STATE_EVERY = int(os.environ.get('GRASP_SIM_JS_EVERY', '1'))  # 1/12: 1 = joint states a ogni passo (1 kHz con DT 1 ms)  # physics steps (2 ms each): 2 = 250 Hz; 13/11: 1 = 500 Hz for the
# motion CSVs of franka_replay.sh (the real FR3 publishes 1 kHz; 1 kHz here would need a 1 ms physics step: ~0.5 x real time)
COMMAND_TIMEOUT_S, BRAKE_S = 0.1, 0.2
KP = np.array([120.0, 120.0, 120.0, 100.0, 40.0, 40.0, 20.0])  # rt_torque_controller.cpp defaults
KD = np.array([30.0, 30.0, 30.0, 25.0, 10.0, 10.0, 5.0])
E_MAX, P_MAX = 1.0, 0.15
TORQUE_LIMIT = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0])
# 15/11/2026 (the user: the FR3 twin must be as faithful as the KUKA one): the real FR3 joint logs at 1 kHz (bag cbf_new 8/10) peak at
# 1.15-1.75 rad/s, the twin's FR3 reached 13.8 rad/s on joint 6: the twin lacked what the real chain has between qddot and the motors.
# The twin adds, with the defaults of franka_rt_controllers/src/rt_torque_controller.cpp: (1) the velocity ceiling/floor
# on the integrated reference, the FR3 firmware's position-based envelope (qdot_max, velocity_q_ref_*, deceleration_limit,
# velocity_offset) x qdot_margin 0.95; (2) the smoothstep fade of the feedforward torque within ff_fade_band 0.25 rad/s of the
# envelope, in the direction it pushes; (3) the firmware reflex: a joint past qdot_max (or outside its envelope) -> the robot stops
# ('joint_velocity_violation'): the arm brakes and the event goes out on /grasp_sim/reflex (the trial fails, as on the real robot)
# 1/12/2026 (the user: "exactly the FR3 at 1 kHz"): what the real chain has between the controller and the joints and the twin did not:
# (1) franka_hardware/src/robot.cpp writeOnceJointEfforts: franka::limitRate(kMaxTorqueRate = 1000 Nm/s, tau_J, tau_J_d) on the command
# (the user torque, gravity excluded: the firmware adds it), torque_command_rate_limiter_active_ true by default (robot.hpp);
# (2) libfranka's 1 kHz loop: the command computed on the state of cycle k is applied at cycle k+1 (1 ms).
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


def _depth_kernel(depth, samples, sigma, lo, hi):
    """Same float32 order and round-to-even as DepthNoise and the 16UC1 conversion."""
    result = np.empty(depth.shape, np.uint16)
    src, dst = depth.ravel(), result.ravel()
    for i in range(src.size):
        d = src[i]
        if lo < d < hi:
            noisy = d * d * sigma * samples[i] + d
            dst[i] = np.uint16(min(max(np.rint(noisy * np.float32(1000)), 0), 65535))
        else:
            dst[i] = 0
    return result


_compiled_depth = None
if COMPACT:
    try:
        from numba import njit
    except ImportError:
        pass  # The regular NumPy path works without Numba.
    else:
        _compiled_depth = njit(cache=True)(_depth_kernel)


def depth_mm(depth, noise):
    if _compiled_depth is not None and depth.dtype == np.float32:
        return _compiled_depth(depth, noise.samples(depth), np.float32(noise.sigma),
                               np.float32(noise.lo), np.float32(noise.hi))
    z = noise(depth)
    z *= 1000.
    np.rint(z, out=z)
    return np.clip(z, 0, 65535, out=z).astype(np.uint16)


def image_bytes(frame):
    """Copy the contiguous image into the ROS array without a temporary bytes object."""
    data = array.array('B')
    data.frombytes(memoryview(np.ascontiguousarray(frame)).cast('B'))
    return data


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
YIELD_N = 15.0   # 10/12/2026: the person gives way over this robot-hand force
YIELD_TAU = 0.5
# For contact validation keep robot-person collisions on even during scripted withdrawal.
STRICT_CONTACT = os.environ.get('GRASP_SIM_STRICT_CONTACT') == '1'
# 22/12/2026 (contacts of 382-2991 N, all with the giver's thumb after the let-go, the gripper having stayed 2-8 cm from the hand):
# 1. solref's direct stiffness is an acceleration per metre [1/s^2]: 1 cm into a finger gave 200-2500 N by the robot's apparent mass
#    there, not the ~20 N intended (isolated test); 2. the fingers went from the grip to open in one step, with no motion between.
# FINGER_SPRING: a real spring of FINGER_K N/m, the same everywhere on the robot; FINGER_OPEN_S: they open in this time, and a finger
# that meets the robot stops and gives way (over FINGER_GIVE_N). Every contact is still measured and counted. Both off: as before
FINGER_SPRING = os.environ.get('GRASP_SIM_FINGER_SPRING') == '1'
FINGER_OPEN_S = float(os.environ.get('GRASP_SIM_FINGER_OPEN_S', '0'))
# 22/12 night (force log of ZA, phone: 33 N; the user: "the finger enters the gripper: it must avoid it as it extends"): the scripted opening
# went through the gripper, 18 mm inside its body. FINGER_AVOID: at every step the finger keeps FINGER_CLEAR_M from the gripper's own
# shapes: it opens, stops, goes back, spreads (at most FINGER_SIDE_RAD) or bends backwards at the knuckle (FINGER_BACK_RAD), as open_step
# chooses. A gripper that still reaches it is a contact like any other, measured and counted. Also the first 1 ms of a contact,
# computed with the stiffness of the last body met (12.9 N, then 2.8 N at the same depth), starts from the softest one. Off: as before
FINGER_AVOID = os.environ.get('GRASP_SIM_FINGER_AVOID') == '1'
FINGER_CLEAR_M, FINGER_SIDE_RAD, FINGER_BACK_RAD, FINGER_TURN_RAD_S = 0.003, 0.35, 0.44, 4.0
FINGER_K, FINGER_D, FINGER_GIVE_N, FINGER_OPEN_DT = 2000.0, 0.05, 1.0, 0.005
FORCE_LOG = open(os.environ['GRASP_SIM_FORCE_LOG'], 'w', buffering=1) if os.environ.get('GRASP_SIM_FORCE_LOG') else None   # 22/12: see force_log
LETGO_OPEN_S = 1.0   # 10/12/2026: the released object free of the hand this long
STIFF_S, FINGER_ARMATURE = 0.004, 1.0  # 1/12: 4 ms fissi (= 2 dt del vecchio passo da 2 ms): stesso contatto a 1 kHz
ROBOT, HAND = 3, 2             # contype / conaffinity bits: robot-hand and robot-objects collide, hand-objects not
# 2/12, 11:00 (the user: "keep physics and collisions: the object cannot go through my hand, nor the hand through my body, nor the
# robot through any of it"): with the KUKA person the robot's contype also has bit 4 (VISUAL_HARD): the visible fingers and the hanging
# hand (mocap, posed by twin_body) block the robot; the hand body (the palm's skin) meets the objects (bit 1) and the person (bit 2)
VISUAL_HARD = 4
TICK_N = max(1, int(round(float(os.environ.get('GRASP_SIM_TICK_MS', '1')))))   # 11/12: the nodes' clock every TICK_N physics steps (main loop)
# The physics of the hand-over (2/12, the user: "the gripper colliding with the hand, the object, its real weight"):
#   hand    a body with mass (HAND_MASS, ~ a hand and wrist) held at the tracker's pose by a soft weld: a pushed hand gives way like a
#           relaxed human arm, 300-600 N/m (Mussa-Ivaldi, Hogan & Bizzi, J Neurosci 1985), HAND_TAU sets ~400 N/m
#   object  held by a soft weld to the hand (OBJ_TAU), not placed: the gripper's pads push and squeeze a body with its own mass; when
#           the person lets go only the physics decides if it stays between the fingers
#   contact robot-hand contact force published on /grasp_sim/hand_force (max over each 10 ms), robot-person body too
HAND_MASS, HAND_TAU, OBJ_TAU = 0.45, 0.034, 0.02   # 0.45 / 0.034^2 ~ 390 N/m
# real masses where scene.py's were light: the soup can as YCB 005_tomato_soup_can (349 g, Calli et al. 2015), a 20 x 6 cm bottle
# full (~0.45 L of water + the bottle). The other grasp_sim objects are within the range of their real counterparts
REAL_MASS = {'can': 0.35, 'bottle': 0.45}
# The person (2/12, the user: "the simulation with the real man of the KUKA"): the KUKA twin's person (human/twin_body.py: the user's
# bone lengths, MakeHuman skin, the arm by two-bone IK to the tracker's palm). Drawn by its skin; its capsules (arms, torso, head, legs)
# collide with the robot; the fingers are visual, the hand's collision is the hand body. Posed at 30 Hz of simulated time.
HIDDEN = 4   # geom group not drawn by the viewer nor the cameras
OBJ_GROUP = 1   # 2/12: the objects' own group: the person's fingers close on them (twin_body.fingers rays)
import re as _re
import sys as _sys
_sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'human'))
# 2/12 (the user: "he moves too much, I stood still: only offering and the quick moves of hand and object"): the scripted body
# (standing still, the arm by two-bone IK to the hand), not the motion library of the bags; GRASP_SIM_PERSON_MOTION=data for that
# 2/12 later (the user: "the arm is twisted"; "he may move a little, smoothly, mostly the arms"): the library body (the elbow where
# the user kept it, the hand turned within the wrist's ranges as cell_sim.py) held still and re-matched every 4 s with a 0.35 s
# crossfade; GRASP_SIM_PERSON_MOTION=ik the scripted body
# 2/12, 10:05 (the user: "the free arm bends backwards; anatomical limits on every joint; no self-penetration"): back to the scripted
# body with explicit limits (twin_body.limits: elbow 0-145 deg, the elbow's swivel within the wrist's and shoulder's ranges and out of
# the torso, the hand turned within the wrist's ranges), the free arm hanging (elbow ~16 deg forward); GRASP_SIM_PERSON_MOTION=data
# the library body
os.environ.setdefault('SIM_BODY', 'ik')
os.environ.setdefault('SIM_FULL_SUPINATION', '1')   # 2/12: the palm-up offer (twin_body.WRIST_ROM)
import twin_body as TB
import grips as GR
TB.FLOOR = scene.FLOOR_Z


def volume(kind, size):
    if kind == 'sphere':
        return 4.0 / 3.0 * np.pi * size[0] ** 3
    if kind == 'cylinder':
        return np.pi * size[0] ** 2 * 2.0 * size[1]
    if kind == 'capsule':
        return np.pi * size[0] ** 2 * (2.0 * size[1] + 4.0 / 3.0 * size[0])
    return 8.0 * np.prod(size)


_MESHES, _EXCL = set(), []


def build_model():
    _MESHES.clear()
    _EXCL.clear()
    spec = mujoco.MjSpec.from_file(FR3_XML)
    for element in [*spec.actuators, *spec.keys]:  # torque from qddot; the keyframe holds the deleted actuators
        spec.delete(element)
    spec.option.timestep = DT
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC  # grasps: elliptic cone, impratio 10 (MuJoCo docs)
    spec.option.impratio = 10.0
    # 21/12/2026: a held object crept out of the closed fingers at 2-2.7 mm/s with 33 N per finger, well inside the friction cone (the
    # regularised friction of the soft contacts): ball 66.6 -> 60.4 mm in 3.4 s, cube 56.3 -> 51.5; 'no confirmation' from the hand,
    # closings on nothing, drops. The no-slip pass (MuJoCo docs, made for this) brings it to 0: isolated test of 21/12. 0 = as before
    spec.option.noslip_iterations = int(os.environ.get('GRASP_SIM_NOSLIP', '0'))
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 720  # D455 frames
    for geom in spec.geoms:
        if geom.name.endswith('_collision'):
            geom.contype = geom.conaffinity = ROBOT
            geom.contype = ROBOT | VISUAL_HARD
            if 'finger' in geom.name:
                geom.condim, geom.friction, geom.solref = 4, [1.0, 0.01, 0.0001], [STIFF_S, 1.0]
                # 21/12: the fingers crossed thin objects (isolated test at 35 N: an 8 mm stick read 1.3 mm, a 10 mm pen 5.7), so the
                # brain called them 'closed on nothing'. MuJoCo mixes the solimp of the two geoms: the object's alone is not enough.
                # GRASP_SIM_STIFF_FINGERS=1: full impedance on the fingers too (stick 5.3, pen 8.0); 0 = as before
                if os.environ.get('GRASP_SIM_STIFF_FINGERS', '0') == '1':
                    geom.solimp = [0.99, 0.999, 0.001, 0.5, 2.0]
    # fingers at the hand origin of the URDF, sliding along +-y of the hand (fr3_finger_joint1 / 2)
    for name, joint in (('fr3_leftfinger', scene.FINGERS[0]), ('fr3_rightfinger', scene.FINGERS[1])):
        body = spec.body(name)
        body.pos = [0.0, 0.0, 0.0584]
        body.add_joint(name=joint, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0.0, 1.0, 0.0],
                       range=[0.0, scene.FINGER_OPEN_M], limited=mujoco.mjtLimited.mjLIMITED_TRUE,
                       # The default 20 ms stop lets the pads cross by over 1 cm
                       # if an object slips. Stiffen only the joint end stops.
                       solref_limit=[2.0 * DT, 1.0],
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
    # 9/12/2026 (the user: "the camera and its mount on the twin as on the real robot"): the D405 body and Franka's printed mount
    # (guide R02241, Oct 2025: screwed to the flange with one of the hand's M6 screws, the camera on the hand's front face, axis
    # parallel to the fingers, 52.5 mm from the flange axis, 65.5 mm under the flange; the 14/10 AprilTag extrinsics put the
    # colour optical frame at 60 / 73 mm, the colour imager ~9 mm off the body centre). Visual only (contype 0): the D455 sees
    # them, the D405 does not (behind its lens), the grasp physics is unchanged. GRASP_SIM_CAM_MOUNT=0: without them
    # 10/12/2026 (the user: "the robot has physics, the camera and its support too: neither the robot nor the camera may hit the
    # hand or the object"): the D405 and its mount collide as the arm's collision geoms do (contype 7 / conaffinity 3), not with
    # the hand / fingers / flange they are screwed to (excluded pairs below). GRASP_SIM_CAM_COLLIDE=0: visual only, as before
    CAM_CT, CAM_CA = 7, 3
    R5, t5 = scene.CAMERAS['d405']['pose']
    link7 = spec.body('fr3_link7')
    o = scene.LINK8_IN_LINK7 + t5                    # colour optical origin in fr3_link7 (= fr3_link8 + 0.107 z)
    q5 = scene.matrix_quat(R5)
    # D405 body 42 x 42 x 23 mm: centre 9 mm along the optical x (the colour imager is the left one), 11.5 mm behind the lens
    link7.add_geom(name='d405_body', type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.021, 0.021, 0.0115],
                   pos=o + R5 @ np.array([0.009, 0.0, -0.0115]), quat=q5, rgba=[0.12, 0.12, 0.13, 1.0],
                   contype=CAM_CT, conaffinity=CAM_CA, group=1, mass=0.0)
    link7.add_geom(name='d405_lens', type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.006, 0.001, 0.0],
                   pos=o + R5 @ np.array([0.0, 0.0, 0.0005]), quat=q5, rgba=[0.02, 0.02, 0.05, 1.0],
                   contype=CAM_CT, conaffinity=CAM_CA, group=1, mass=0.0)
    # the mount. 23/12/2026, from the user's four photos of the real one (scale: the D405's 42 mm side): a printed bracket square with the
    # hand, a 17 mm block between the hand and the camera, its lip in the recess of the hand's broad face, the shelf over the camera's
    # back. With the camera where the hand-eye calibration of 23/12 puts it, the lip ends 1.7 cm from the flange axis = the bottom of the
    # recess of the hand's mesh (before: an 8 mm plate, turned 12 deg from the hand, 1-2 cm short of the recess)
    side = R5[:, 1] * np.array([1.0, 1.0, 0.0])
    side = side / np.linalg.norm(side)
    f0 = scene.LINK8_IN_LINK7
    mid = o + R5 @ np.array([0.009, 0.0, 0.0])
    side = side if side @ (mid - f0) > 0.0 else -side       # from the flange axis towards the camera
    across = np.cross([0.0, 0.0, 1.0], side)
    q_m = scene.matrix_quat(np.column_stack([side, across, [0.0, 0.0, 1.0]]))
    inner, w0 = float(side @ (mid - f0)) - 0.021, float(across @ (mid - f0))   # the camera's side facing the hand
    back = float(o[2] - f0[2]) - 0.023                                        # the camera's back, under the flange
    if back > 0.0:   # 22/12: not for a camera taped to the flange itself (FR3_D405_EXTRINSICS of the lab of 22/12): no mount
        for name, (a, b), half, (z0, z1) in (('block', (inner - 0.017, inner), 0.018, (0.0, back + 0.0075)),
                                             ('top', (inner - 0.012, inner - 0.0035), 0.018, (-0.007, 0.0)),
                                             ('lip', (inner - 0.022, inner - 0.017), 0.018, (0.0045, 0.0185)),
                                             ('shelf', (inner, inner + 0.042), 0.021, (back - 0.009, back))):
            link7.add_geom(name=f'd405_mount_{name}', type=mujoco.mjtGeom.mjGEOM_BOX, size=[(b - a) / 2, half, (z1 - z0) / 2],
                           pos=f0 + (a + b) / 2 * side + w0 * across + np.array([0.0, 0.0, (z0 + z1) / 2]),
                           quat=q_m, rgba=[0.06, 0.06, 0.07, 1.0], contype=CAM_CT, conaffinity=CAM_CA, group=1, mass=0.0)
        # the plug and the cable's stiff end (utils/tool_geometry.D405_PLUG, 23/12, on the D455 images of the real arm)
        link7.add_geom(name='d405_mount_plug', type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.0165, 0.008, 0.008],
                       pos=o + R5 @ np.array([-0.0285, 0.0, -0.012]), quat=scene.matrix_quat(R5),
                       rgba=[0.06, 0.06, 0.07, 1.0], contype=CAM_CT, conaffinity=CAM_CA, group=1, mass=0.0)

    names = {b.name for b in spec.bodies}
    for b2 in ('fr3_link6', 'fr3_link8', 'fr3_hand', 'fr3_leftfinger', 'fr3_rightfinger'):
        if b2 in names:
            spec.add_exclude(bodyname1='fr3_link7', bodyname2=b2)

    world = spec.worldbody
    world.add_light(pos=[0.6, 0.0, 2.5], dir=[0.0, 0.0, -1.0], diffuse=[0.6, 0.6, 0.6], castshadow=False)
    world.add_light(pos=[1.6, -0.6, 1.8], dir=[-0.6, 0.3, -0.7], diffuse=[0.4, 0.4, 0.4], castshadow=False)
    world.add_geom(name='table', type=mujoco.mjtGeom.mjGEOM_BOX, size=scene.TABLE['half'], pos=scene.TABLE['pos'],
                   rgba=[0.90, 0.90, 0.88, 1.0], conaffinity=1 | HAND)   # 2/12: the hand body rests on it, no way through
    world.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[4.0, 4.0, 0.1],
                   pos=[0.0, 0.0, scene.FLOOR_Z], rgba=[0.55, 0.55, 0.52, 1.0])

    # objects textured (checker + random marks, tinted with the object colour): plain colours gave the D405 optical
    # flow of the grasp pose node nothing to track (sim 28-29/10: 14 % of the object tracks against 81 % on the real
    # bag, grasps dragged ~10 cm by wrong flow)
    spec.add_texture(name='object_texture', type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, width=128, height=128, rgb1=[1.0, 1.0, 1.0],
                     rgb2=[0.6, 0.6, 0.6], mark=mujoco.mjtMark.mjMARK_RANDOM, random=0.2, markrgb=[0.15, 0.15, 0.15])
    for i, (name, o) in enumerate(scene.OBJECTS.items()):
        if name in REAL_MASS:
            o = dict(o, mass=REAL_MASS[name])
        material = spec.add_material(name=f'{name}_material', rgba=list(o['parts'][0][4]), texrepeat=[3.0, 3.0],
                                     texuniform=True)
        material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'object_texture'
        body = world.add_body(name=name, pos=PARK + [0.0, 0.3 * i, 0.0])
        body.add_freejoint(name=name)
        total = sum(volume(kind, size) for kind, size, *_ in o['parts'])
        for j, (kind, size, pos, quat, rgba) in enumerate(o['parts']):
            g_ = body.add_geom(name=f'{name}_{j}', type=GEOM[kind], size=list(size) + [0.0] * (3 - len(size)), pos=pos,
                               quat=quat, material=f'{name}_material', mass=o['mass'] * volume(kind, size) / total, condim=4,
                               friction=[1.0, 0.01, 0.0001], solref=[STIFF_S, 1.0], group=OBJ_GROUP)
            # 20/12 (the pen, 10 mm, read 4.5 mm by the closed Franka Hand; pencils and chopsticks of 7-9 mm read under the 1.5 mm
            # 'closed on nothing' and let go): the same soft contact lets the fingers cross thin round parts. GRASP_SIM_THIN_R_M: the
            # same full impedance on cylinders and capsules up to this radius [m]; unset/0 = as before
            thin_r = float(os.environ.get('GRASP_SIM_THIN_R_M', '0') or 0)
            if (kind == 'box' and min(size) <= 0.003) or (thin_r > 0 and kind in ('cylinder', 'capsule') and size[0] <= thin_r):
                # 10/12/2026 (twin vis10b / rho93, the cup held in the fist: the fingers slowed at 8-9 mm and went on to 0, through
                # the 4 mm wall): the default soft contact lets 40 N per finger cross a thin wall. A wall of a real cup does not
                # give: full impedance within 1 mm of penetration on the thin parts only (the cup's wall); 0 = as before
                g_.solimp = [0.99, 0.999, 0.001, 0.5, 2.0]

    for i, posture in enumerate(scene.POSTURES):
        park = PARK + [0.0, -0.5 - 0.5 * i, -1.0]   # under the floor
        world.add_body(name='hand_' + posture, mocap=True, pos=park)
        body = world.add_body(name='handbody_' + posture, pos=park, gravcomp=1.0)
        body.add_freejoint(name='handbody_' + posture)
        # 2/12, 11:00: the hand body IS the visible palm: the convex hull of the MakeHuman palm skin (human/grips.palm_skin, the
        # hand frame; the left hand mirrored), the objects resting on it and the person's body pushing it (the capsule hand was
        # ~2 cm inside the skin: objects placed on it sank into the visible palm). The fingers are twin_body's phalanges (mocap)
        mname = 'palm_skin_' + ('l' if posture.endswith('_l') else 'r')
        if mname not in _MESHES:
            Vp = GR.palm_skin()[0] * (np.array([1.0, -1.0, 1.0]) if mname.endswith('_l') else 1.0)
            spec.add_mesh(name=mname, uservert=Vp.ravel().tolist())
            _MESHES.add(mname)
        body.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mname, rgba=scene.SKIN, contype=HAND,
                      conaffinity=HAND | 1, mass=HAND_MASS, group=HIDDEN, condim=4, friction=[1.0, 0.01, 0.0001],
                      solref=[STIFF_S, 1.0])
        eq = spec.add_equality(name='hold_' + posture, type=mujoco.mjtEq.mjEQ_WELD, name1='hand_' + posture,
                               name2='handbody_' + posture, objtype=mujoco.mjtObj.mjOBJ_BODY)
        eq.data = np.r_[np.zeros(6), 1.0, 0.0, 0.0, 0.0, 1.0]
        eq.solref = [HAND_TAU, 1.0]
        for name in scene.OBJECTS:   # the object in this hand: off until the person holds it
            eo = spec.add_equality(name=f'grip_{posture}_{name}', type=mujoco.mjtEq.mjEQ_WELD, name1='handbody_' + posture,
                                   name2=name, objtype=mujoco.mjtObj.mjOBJ_BODY, active=False)
            eo.data = np.r_[np.zeros(6), 1.0, 0.0, 0.0, 0.0, 1.0]
            eo.solref = [OBJ_TAU, 1.0]
        spec.add_exclude(bodyname1='handbody_' + posture, bodyname2='world')
        for fa in ('pb_forearm_l', 'pb_forearm_r'):
            _EXCL.append(('handbody_' + posture, fa))
    # the giver's whole body, visual only (no contacts: the physics of the hand-over is the hand's): standing at the table's
    # -y side, facing the robot; the upper arm joins the shoulder to the elbow of the hand's forearm at every step
    # 2/12: contype 0 / conaffinity 1: the person meets the robot (contype 3) and the objects (1), never itself nor the hand body
    # (2): its overlapping capsules made ~500 useless contacts per step (the twin at 17 % of real time)
    # 2/12, 11:00: conaffinity 1 | 2: the person meets the robot, the objects AND the hand body (the hand cannot go into the body)
    coll = 'contype="0" conaffinity="3"'
    xml = TB.xml(HIDDEN, HIDDEN) + '<body name="hand" mocap="true"/>'
    xml = _re.sub(r'<geom ', f'<geom {coll} ', xml)
    # the wrists: visual only; the fingers and the hanging hand: they block the robot only (VISUAL_HARD), not the objects (the
    # fingers close on them by rays) nor the hand body
    hard = f'contype="0" conaffinity="{VISUAL_HARD}"'
    xml = _re.sub(r'(<body name="pb_(?:wrist_)[^>]*>)(.*?)(</body>)',
                  lambda mt: mt.group(1) + mt.group(2).replace(coll, 'contype="0" conaffinity="0"') + mt.group(3), xml)
    xml = _re.sub(r'(<body name="pb_(?:f_|hang_hand)[^>]*>)(.*?)(</body>)',
                  lambda mt: mt.group(1) + mt.group(2).replace(coll, hard) + mt.group(3), xml)
    child = mujoco.MjSpec.from_string(f'<mujoco><worldbody>{xml}</worldbody>{TB.skin_xml()}</mujoco>')
    spec.attach(child, frame=world.add_frame(), prefix='')
    for b1, b2 in _EXCL:
        spec.add_exclude(bodyname1=b1, bodyname2=b2)
    person = world.add_body(name='person', mocap=True, pos=PARK + [0.0, 0.0, -2.0])
    for kind, size, pos, rgba in scene.PERSON_PARTS:
        person.add_geom(type=GEOM[kind], size=list(size) + [0.0] * (3 - len(size)), pos=pos, rgba=rgba,
                        contype=0, conaffinity=0,
                        group=HIDDEN)
    arm = world.add_body(name='upper_arm', mocap=True, pos=PARK + [0.0, 0.0, -2.0])
    arm.add_geom(name='upper_arm', type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.042, 0.15, 0.0], rgba=scene.SHIRT,
                 contype=0, conaffinity=0,
                 group=HIDDEN)
    model = spec.compile()
    # 9/12/2026 (KUKA-like pipeline twin: every look ended 'the D405 sees the hand empty'): MuJoCo clips at znear x extent, and the
    # extent is 24.6 m (objects parked 3 m away, the floor): nothing nearer than 24.6 cm to a camera was drawn, while the D405
    # sees from 7 cm and the KUKA-like brain looks at the hand from 10-20 cm. GRASP_SIM_ZNEAR_M: the near clip in metres (0.02 for
    # the D405's real range); unset = as before (the old pipeline looked from 0.38 m)
    if os.environ.get('GRASP_SIM_ZNEAR_M'):
        model.vis.map.znear = float(os.environ['GRASP_SIM_ZNEAR_M']) / max(float(model.stat.extent), 1e-6)
    # 10/12/2026 (val11b-f: the Franka Hand on the person's thumb 2.9-8.2 kN, on the index tip 377 N; the person's fingers are mocap
    # capsules, kinematic, so any overlap was pushed out at the solver's stiffness): a person's finger and arm yield, ~1-3 kN/m
    # (fingertip pulp and joint compliance): their contacts use a direct stiffness of PERSON_K N/m (solref negative: stiffness,
    # damping), geom priority over the robot's so these parameters are the contact's. 1 cm into a finger = ~20 N
    pk = 2000.0
    if pk > 0.0:
        for gi in range(model.ngeom):
            bn_ = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[gi])
            # 10/12 16:50 (v19: 11.5 kN on the person: the palm (handbody_*, welded stiffly to the hand's target) under the gripper):
            # the palm's skin as compliant as the fingers'
            if bn_.startswith('pb_') or bn_.startswith('handbody_'):
                model.geom_priority[gi] = 1
                model.geom_solref[gi] = [-pk, -2.0 * np.sqrt(pk * 0.05)]
                if FINGER_SPRING and bn_.startswith('pb_f_'):   # meets the robot only (VISUAL_HARD)
                    model.geom_condim[gi] = 1   # the soft cone raised the normal force with the sliding speed
                    model.geom_solimp[gi] = [FINGER_D, FINGER_D, 0.001, 0.5, 2.0]
                    model.geom_solref[gi] = finger_spring(model, model.body('fr3_leftfinger').id)
    return model


HANDS_MASK = True   # 12/12: also the D405 hands mask (/d405/d405/hands_mask)
HANDS_NOT = ('pb_body', 'pb_head', 'chest', 'foot', 'knee', 'delt', 'upper', 'thigh', 'shin', 'pelvis', 'neck')
PROF_C = {} if os.environ.get('GRASP_SIM_PROFILE', '0') == '1' else None   # 9/12: wall time inside control()


def finger_turned(pts, curl, side, back):
    """The finger's joints turned at the knuckle pts[0]: side = spread, back = away from curl (the way it closes)."""
    pts = np.asarray(pts, float)
    f = pts[-1] - pts[0]
    f = f / max(fnorm(f), 1e-9)
    n = np.asarray(curl, float) - (np.asarray(curl, float) @ f) * f
    if fnorm(n) < 1e-6 or (side == 0.0 and back == 0.0):
        return pts
    n = n / fnorm(n)
    Q = Rotation.from_rotvec(side * n) * Rotation.from_rotvec(back * np.cross(n, f))
    return pts[0] + Q.apply(pts - pts[0])


def open_step(state, clearance, dt):
    """One step of a giver's finger that opens beside the gripper. state (s, side, back): s 0 grip -> 1 open; clearance(state) -> m from the
    gripper. Of the moves of one step, those FINGER_CLEAR_M away: the most open, least bent one; none: the farthest from the gripper."""
    ds, da = dt / FINGER_OPEN_S, FINGER_TURN_RAD_S * dt
    s0, a0, b0 = state
    direct = (min(s0 + ds, 1.0), a0 - float(np.clip(a0, -da, da)), max(b0 - da, 0.0))
    if clearance(direct) >= 0.012:
        return direct
    best, top = state, None
    for s_ in (s0 + ds, s0, s0 - ds):
        for a_, b_ in ((0, 0), (da, 0), (-da, 0), (0, da), (0, -da)):
            c = (float(np.clip(s_, 0.0, 1.0)), float(np.clip(a0 + a_, -FINGER_SIDE_RAD, FINGER_SIDE_RAD)), float(np.clip(b0 + b_, 0.0, FINGER_BACK_RAD)))
            g = clearance(c)
            v = ((1, c[0] - 0.15 * (abs(c[1]) / FINGER_SIDE_RAD + c[2] / FINGER_BACK_RAD) + 10.0 * min(g, 0.012)) if g >= FINGER_CLEAR_M
                 else (0, g))
            if top is None or v > top:
                best, top = c, v
    return best


def finger_spring_soft(m, robot_bodies):
    """finger_spring of the robot body where it gives the lowest force: before a contact the body is not known."""
    return finger_spring(m, min((b for b in robot_bodies if m.body_invweight0[b][0] > 0.0), key=lambda b: m.body_invweight0[b][0]))


def finger_spring(m, robot_body):
    """solref of a FINGER_K N/m spring against this robot body: MuJoCo scales it by the body's own (approximate) inverse mass."""
    iw = float(m.body_invweight0[robot_body][0])
    return [-FINGER_K * iw, -2.0 * np.sqrt(FINGER_K * FINGER_D * iw)]


def grasp_force_limit():
    """Twin-only setpoint for a new grasp. Keep the controller default as the upper bound."""
    force = float(os.environ.get('GRASP_SIM_GRASP_FORCE_N', scene.GRASP_FORCE_N))
    if not 0.0 < force <= scene.GRASP_FORCE_N:
        raise ValueError(f'GRASP_SIM_GRASP_FORCE_N must be in (0, {scene.GRASP_FORCE_N}]')
    return force


def link_torque(m, d, dofs):
    """Torque [Nm] through the joints after the gearbox: the motor's less friction, damping and the rotor's inertia. At rest: gravity
    less the external forces' share (J^T F)."""
    fr = np.zeros(m.nv)
    rows = np.flatnonzero(d.efc_type[:d.nefc] == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF)
    np.add.at(fr, d.efc_id[rows], d.efc_force[rows])
    return (d.qfrc_applied + d.qfrc_passive + fr - m.dof_armature * d.qacc)[dofs]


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
        self.tb = TB.TwinBody(model)
        self.tb_next = 0.0
        self.tb_hand = model.body_mocapid[body('hand')]
        # 2/12 (the user: "only the hand goes over the table, not the body"): standing at the table's -y edge (chest ellipsoid 12.5 cm
        # deep + 1.5 cm), the upper body leaning at most 4 deg (the head stays behind the edge): only the arm and the hand reach over
        self.tb.stand_max_y = scene.TABLE['pos'][1] - scene.TABLE['half'][1] - 0.165
        self.tb.max_lean_deg = 4.0
        self.tb.both_arms = True     # 2/12: either arm offers (the one whose wrist holds the hand's orientation)
        self.tb.step_max = 0.004     # 2/12: steps of at most 4 mm per pose (0.12 m/s at 30 Hz): smooth
        self.tb.freeze, self.tb.rematch_s, self.tb.body_tau, self.tb.no_step = True, 4.0, 0.35, True
        self.tb.limits = True
        self.tb.sagittal = True    # 2/12: the upper arm never abducted, only raised forward
        self.tb.fingers_later = True   # the fingers posed after the object (wrap_fingers)
        self.hand_R_used = None
        self.tb_torso = None
        self.tb_front_geoms = [g for g in range(model.ngeom) if model.body(model.geom_bodyid[g]).name in ('pb_body', 'pb_head')]
        # 2/12 (the user's screenshot 10:10: the arm thrown up at the start): the person's bodies start at the origin, inside the
        # robot's base, and collide with it until the first offer: parked far below until then
        self.tb.pose(data, np.zeros(2), np.array([0.0, 1.0]), np.zeros(3), np.eye(3), visible=False)
        self.tb_robot = {i for i in range(model.nbody) if model.body(i).name.startswith('pb_')}
        eqid = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, n)
        self.grip_eq = {(p, n): eqid(f'grip_{p}_{n}') for p in scene.POSTURES for n in scene.OBJECTS}
        self.handbody = {p: body('handbody_' + p) for p in scene.POSTURES}
        self.handbody_q = {p: model.jnt_qposadr[joint('handbody_' + p)] for p in scene.POSTURES}
        self.handbody_v = {p: model.jnt_dofadr[joint('handbody_' + p)] for p in scene.POSTURES}
        self.welded = None            # (posture, object) currently held by its soft weld
        self.hand_force_max = 0.0
        self.hand_force_pub = self.create_publisher(Float64MultiArray, '/grasp_sim/hand_force', 10)
        self.hand_actual_pub = self.create_publisher(Float64MultiArray, '/grasp_sim/hand_actual', 10)

        # 22/12: GRASP_SIM_Q0=j1,...,j7: the arm starts where the real one was (a lab run replayed)
        data.qpos[self.arm_q] = [float(x) for x in os.environ['GRASP_SIM_Q0'].split(',')] if os.environ.get('GRASP_SIM_Q0') else scene.Q_HOME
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
        # 22/12: a person of the lab copied (human/lab_track.py, gemello/gesto_registrato.py human:=): [x, y, facing x, y, side (0 l, 1 r)]
        self.person_cmd = None
        self.create_subscription(Float64MultiArray, '/grasp_sim/person', lambda m: setattr(self, 'person_cmd', list(m.data)), 10)
        self.create_subscription(String, '/grasp_sim/held', lambda m: setattr(self, 'held', m.data), 10)
        self.create_subscription(String, '/grasp_sim/offer', self.on_offer, 10)   # 2/12: this trial's way of offering (scene.OFFER)
        # 2/12, 14:30 (the user: "put a timestamp on top of the run, so that from a screenshot you see when it did that"): the viewer's
        # overlay: the PC's clock (as in the screenshots' names), the simulated time, the offer and the executor's phase
        self.overlay = {'offer': '', 'phase': ''}
        self.create_subscription(String, '/handover/grasp_phase', lambda m: self.overlay.__setitem__('phase', m.data.split('|')[0]), 10)
        self.offer_pub = self.create_publisher(String, '/grasp_sim/offer', 10)
        # 2/12 (the user: "the tracker must use the points of the new hand"): the 21 landmarks (MediaPipe order) of the VISIBLE hand
        # (the skin's palm, twin_body's phalanges as they close on the object) in the hand frame, + the simulated time
        self.hand_points_pub = self.create_publisher(Float64MultiArray, '/grasp_sim/hand_points', 10)
        self.create_subscription(Bool, '/grasp_sim/gripper', self._on_gripper_cmd, 10)
        # 13/12/2026 robot-to-human: the Franka Hand's grip force and speed (the brain's give: loosen, open slowly) and the receiver's
        # grab of the object the robot holds (/grasp_sim/r2h_grab True: the hand takes it where it is; False: lets go)
        self.grasp_force = grasp_force_limit()
        self.grip_force, self.grip_speed = scene.GRASP_FORCE_N, scene.GRIPPER_SPEED_M_S
        self.create_subscription(Float64MultiArray, '/grasp_sim/gripper_force', self._on_gripper_force, 10)
        self.r2h = None   # (equality id, object) of the receiver's grab
        self.create_subscription(Bool, '/grasp_sim/r2h_grab', self._on_r2h_grab, 10)
        self.create_subscription(Empty, '/grasp_sim/park', lambda m: setattr(self, 'park_request', True), 10)
        self.park_request = False
        # /grasp_sim/arm_home (10/11): the arm put back at the start pose, at rest. Only for the scenario when the executor is
        # blocked (arm jammed against the table after a collision): the rest of an unattended run stays valid, the trial is marked
        self.arm_home_request = False
        self.create_subscription(Empty, '/grasp_sim/arm_home', lambda m: setattr(self, 'arm_home_request', True), 10)
        self.parked = {n: data.qpos[a:a + 7].copy() for n, a in self.obj_q.items()}
        # 2/12 (the twin at 17 % of real time: the parked objects on the floor made ~500 contacts per step, the containers ~80 each):
        # an object not in play is held at its parked pose with no collisions; in play: the held one, the last one, the placed one
        self.coll0 = {n: (model.geom_contype[g].copy(), model.geom_conaffinity[g].copy()) for n, g in self.obj_geoms.items()}
        self.asleep = set()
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
        self.hands_pub = self.create_publisher(Image, '/d405/d405/hands_mask', 5) if HANDS_MASK else None
        # contact force on the robot (hand, fingers, links) in the base frame, as O_F_ext_hat_K of the real robot
        # (franka_robot_state_broadcaster external_wrench_in_base_frame): the executor's contact check
        self.wrench_pub = self.create_publisher(
            WrenchStamped, '/NS_1/franka_robot_state_broadcaster/external_wrench_in_base_frame', 10)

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
        # 9/12 (real time): the same torque in one call, the jacobian of the robot subtree's centre of mass times its mass
        # (sum_b J_com,b^T m_b g = J_subtree^T M g when the subtree is exactly the robot's massive bodies; checked at start)
        if getattr(self, '_grav_fast', None) is None:
            self._grav_fast = False
            try:
                g_old = self.gravity_slow()
                tops = [b for b in self.robot_bodies if b > 0 and int(self.m.body_parentid[b]) not in self.robot_bodies]
                root = tops[0] if len(tops) == 1 else -1
                self._grav_root = root
                g_new = self.gravity_subtree()
                same = {b for b in range(1, self.m.nbody) if self.m.body_mass[b] > 0 and self._in_subtree(b, root)} == \
                       {b for b in range(1, self.m.nbody) if self.m.body_mass[b] > 0.0 and b in self.robot_bodies}
                self._grav_fast = bool(same and np.allclose(g_old, g_new, atol=1e-6))
                self.get_logger().info(f'gravity: subtree jacobian {"on" if self._grav_fast else "off"} (max diff '
                                       f'{float(np.max(np.abs(g_old - g_new))):.2e} N m, same bodies {same})')
            except Exception as error:  # noqa: BLE001
                self.get_logger().warn(f'gravity: subtree jacobian off ({error})')
        return self.gravity_subtree() if self._grav_fast else self.gravity_slow()

    def _in_subtree(self, b, root):
        while b > 0:
            if b == root:
                return True
            b = int(self.m.body_parentid[b])
        return False

    def gravity_subtree(self):
        m, d = self.m, self.d
        if not hasattr(self, '_jacs'):
            self._jacs = np.zeros((3, m.nv))
        mujoco.mj_jacSubtreeCom(m, d, self._jacs, self._grav_root)
        return (-(self._jacs.T @ (m.body_subtreemass[self._grav_root] * m.opt.gravity)))[self.arm_v]

    def gravity_slow(self):
        """The arm's gravity torque at the present q (what the FR3 firmware adds to the command): sum of J_com^T m g over the bodies."""
        m, d = self.m, self.d
        if not hasattr(self, '_jacp'):
            self._jacp = np.zeros((3, m.nv))
        out = np.zeros(m.nv)
        if not hasattr(self, '_grav_bodies'):   # 2/12: only the robot's bodies (the others add nothing on the arm's joints, 114 jacobians)
            self._grav_bodies = [b for b in range(1, m.nbody) if m.body_mass[b] > 0.0 and b in self.robot_bodies]
        for b in self._grav_bodies:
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
            lo, hi = qdot_envelope(q)
            self.qd_des = np.clip(self.qd_des, lo, hi)
            self.qd_des = np.clip(self.qd_des, qd - E_MAX, qd + E_MAX)
            self.q_des = np.clip(self.q_des + self.qd_des * DT, q - P_MAX, q + P_MAX)
        else:
            self.qd_des, self.q_des = qd.copy(), q.copy()
        _tp = time.perf_counter()
        # 9/12: M_arm @ a as (M @ v)[arm] with v = a on the arm's dofs and 0 elsewhere (mj_mulM on the sparse M: the same numbers,
        # without building the full nv x nv matrix at every 1 ms step)
        if not hasattr(self, '_mv'):
            self._mv, self._mres = np.zeros(m.nv), np.zeros(m.nv)
        self._mv[:] = 0.0
        self._mv[self.arm_v] = a
        mujoco.mj_mulM(m, d, self._mres, self._mv)
        tau_ff = self._mres[self.arm_v].copy()
        lo, hi = qdot_envelope(q)
        margin = np.where(tau_ff > 0.0, hi - qd, qd - lo)
        x = np.clip(margin / FF_FADE, 0.0, 1.0)
        tau_ff = tau_ff * np.where(tau_ff == 0.0, 1.0, x * x * (3.0 - 2.0 * x))
        tau = (tau_ff + d.qfrc_bias[self.arm_v]
               + KP * (self.q_des - q) + KD * (self.qd_des - qd))
        _tp = time.perf_counter()
        g = self.gravity()
        if PROF_C is not None:
            PROF_C['gravity'] = PROF_C.get('gravity', 0.0) + time.perf_counter() - _tp
        user = np.clip(tau - g, -TORQUE_LIMIT, TORQUE_LIMIT)          # tau_J_d: what the controller sends (gravity: firmware)
        prev = getattr(self, 'tau_user_prev', None)
        if prev is not None:                                          # franka::limitRate(kMaxTorqueRate, tau_J, tau_J_d)
            user = np.clip(user, prev - MAX_TORQUE_RATE * DT, prev + MAX_TORQUE_RATE * DT)
        self.tau_user_prev = user
        applied = getattr(self, 'tau_applied_next', None)               # computed on the previous cycle's state: 1 ms later
        self.tau_applied_next = user
        tau = (applied if applied is not None else user) + g
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[self.arm_v] = tau

        # 10/12/2026 (tazza10p: the cup held at 5.8 mm with 1-2 N per contact, slipped on the lift): the reference stopped at 0 and the
        # PD gave 2000 N/m x 2.9 mm = 6 N, not the Franka Hand's grasp force. A grasp() pushes with its force: the reference goes 2 cm
        # past closed, the PD saturates at GRASP_FORCE_N on an object (the finger joint's limit stops it on nothing)
        target = -0.02 if self.close else scene.FINGER_OPEN_M
        self.finger_ref += np.clip(target - self.finger_ref, -self.grip_speed * DT, self.grip_speed * DT)
        f = 2000.0 * (self.finger_ref - d.qpos[self.finger_q]) - 40.0 * d.qvel[self.finger_v]
        d.qfrc_applied[self.finger_v] = np.clip(f, -self.grip_force, self.grip_force)

        if hand is not None:
            _tp = time.perf_counter()
            hand = self.filter_hand(hand)
            if PROF_C is not None:
                PROF_C['filter_hand'] = PROF_C.get('filter_hand', 0.0) + time.perf_counter() - _tp
        posture = scene.hand_posture(held) if held else (scene.hand_posture(self.last_object)
                                                         if self.last_object else 'cup')
        if hand is None:
            self.hand_vis = None
        for p, i in self.mocap.items():
            if p == posture and hand is not None:
                R_t = hand[1] if getattr(self, 'hand_R_used', None) is None else self.hand_R_used
                hv = getattr(self, 'hand_vis', None)
                if hv is not None:   # 2/12, 11:50: where the person's arm holds the hand (place_person)
                    d.mocap_pos[i], d.mocap_quat[i] = hv[0], scene.matrix_quat(hv[1])
                else:
                    d.mocap_pos[i], d.mocap_quat[i] = self.within_reach(np.asarray(hand[0], float), R_t), scene.matrix_quat(R_t)
                # 10/12/2026 (the user: "contacts with the hand moderate, as the KUKA's in the lab", KUKA max 12.3 N; the twin had
                # 142-1903 N, the hand driven into the gripper by its soft weld): a person touching the robot over YIELD_N gives way,
                # the hand's target goes where the hand is; it comes back in YIELD_TAU once the contact is over
                yo = getattr(self, 'yield_off', np.zeros(3))
                hb_ = self.handbody[p]
                if getattr(self, 'hand_force_now', 0.0) > YIELD_N:
                    yo = d.xpos[hb_] - d.mocap_pos[i] + yo * 0.0
                else:
                    yo = yo * np.exp(-DT / YIELD_TAU)
                self.yield_off = yo
                d.mocap_pos[i] = d.mocap_pos[i] + yo
            else:
                d.mocap_pos[i] = self.park[p]
            a, v = self.handbody_q[p], self.handbody_v[p]
            if fnorm(d.qpos[a:a + 3] - d.mocap_pos[i]) > 0.25:
                d.qpos[a:a + 3], d.qpos[a + 3:a + 7], d.qvel[v:v + 6] = d.mocap_pos[i], d.mocap_quat[i], 0.0
                if self.welded is not None and self.welded[0] == p:   # 2/12: the object it holds jumps with it
                    n_ = self.welded[1]
                    p_g, R_g = self.grip[n_]
                    Rm = scene.quat_matrix(d.mocap_quat[i])
                    oa, ov = self.obj_q[n_], self.obj_v[n_]
                    d.qpos[oa:oa + 3] = d.mocap_pos[i] + Rm @ np.asarray(p_g, float)
                    d.qpos[oa + 3:oa + 7] = scene.matrix_quat(Rm @ np.asarray(R_g, float))
                    d.qvel[ov:ov + 6] = 0.0
        self.posture_now = posture
        if getattr(self, '_opening', None) is not None and d.time >= getattr(self, '_open_next', 0.0):
            self._open_next = d.time + FINGER_OPEN_DT
            self.open_fingers(FINGER_OPEN_DT)
        if hand is not None:
            _tp = time.perf_counter()
            self.place_person(hand)
            if PROF_C is not None:
                PROF_C['place_person'] = PROF_C.get('place_person', 0.0) + time.perf_counter() - _tp
        elif self.tb is not None and self.tb_torso is not None:
            self.tb_torso, self.hand_R_used, self.hand_vis = None, None, None   # the next offer: a new standing point
            self._opening = None
            self.body_offset = np.zeros(3)
            self.tb.sag_phi = {}                            # and a new arm branch
            self.tb.pose(self.d, np.zeros(2), np.array([0.0, 1.0]), np.zeros(3), np.eye(3), visible=False)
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
        self.sleep_n = getattr(self, 'sleep_n', 0) + 1
        if self.sleep_n % 20 == 1:
            _tp = time.perf_counter()
            self.sleep_parked()
            if PROF_C is not None:
                PROF_C['sleep_parked'] = PROF_C.get('sleep_parked', 0.0) + time.perf_counter() - _tp
        _tp = time.perf_counter()
        self.physics_hold(posture, hand)
        if PROF_C is not None:
            PROF_C['physics_hold'] = PROF_C.get('physics_hold', 0.0) + time.perf_counter() - _tp

    def skin_grip_delta(self, posture):
        """2/12 (the user: "the object seems to float"): the object placements are made for the capsule hand (the fist's centre, the pen's
        pinch point); the visible hand is the skin's: the offset (hand frame) from the capsule hand's grip point to the skin hand's (the
        centre of its closed fist; the point between its thumb's and index's tips), measured once per hand."""
        if self.tb is None:
            return np.zeros(3)
        base, side = posture.replace('_l', ''), ('l' if posture.endswith('_l') else 'r')
        if base not in ('power', 'pinch'):
            return np.zeros(3)
        cache = getattr(self, '_skin_grip', {})
        self._skin_grip = cache
        key = (base, side)
        if key not in cache:
            d = mujoco.MjData(self.m)   # a scratch copy: the real scene untouched
            tb = self.tb
            saved = (tb.side_now, getattr(tb, 'grip', 'side'))
            tb.side_now, tb.grip = ('l' if side == 'l' else 'r'), ('side' if base == 'power' else 'pinch')
            # the skin's left arm holds the left hand: the person's side for this hand
            tb.fingers(d, None, np.zeros(3), np.eye(3), 'hold')
            pos = lambda n: np.asarray(d.mocap_pos[tb.ids[n]], float)
            tip = lambda n: pos(n) + (TB.phalanx_len(n) / 2) * TB.Rotation.from_quat(np.asarray(d.mocap_quat[tb.ids[n]])[[1, 2, 3, 0]]).apply([0, 0, 1.0])
            if base == 'power':
                skin = np.mean([pos(f'f_{f}_{k}') for f in ('index', 'middle', 'ring', 'little') for k in (0, 1)], axis=0)
                caps = scene._power_centre()
            else:
                skin = 0.5 * (tip('f_thumb_2') + tip('f_index_2'))
                caps = np.asarray(scene.object_in_hand('pen')[0], float) if 'pen' in scene.OBJECTS else skin
            if side == 'l':
                caps = caps * np.array([1.0, -1.0, 1.0])
            tb.side_now, tb.grip = saved
            cache[key] = np.clip(skin - caps, -0.04, 0.04)   # at most 4 cm: a sanity bound
            self.get_logger().info(f'skin grip offset {key}: {np.round(cache[key] * 100, 1).tolist()} cm')
        return cache[key]

    def wrap_fingers(self, palm):
        """2/12 (the user: "the object seems to float, not held"): the skin hand's fingers close on the object as the KUKA twin does
        (twin_body.fingers: each phalanx curls until its ray meets the object): around one end in the fist, under it on the palm (a slight
        curl), the pads beside it in the pinch."""
        d, m = self.d, self.m
        name = self.attached
        Rh = getattr(self.tb, 'Rh_used', None)   # 2/12: this pose's (the previous pose's lagged the skin hand by one frame)
        if Rh is None:
            Rh = self.hand_R_used if getattr(self, 'hand_R_used', None) is not None else None
        if Rh is None:
            return
        if not name:
            self.tb.obj_world_verts = None
            self.tb.thumb_target, self.tb.finger_curls = None, None
            self.tb.fingers(d, None, palm, Rh, 'open')
            if getattr(self, '_grip_pts', None) is not None:
                op = {f: np.array([Rh.T @ (q - palm) for q in v]) for f, v in self.tb.chain_pts.items()}
                self._opening = (self._grip_pts, op, palm.copy(), Rh.copy())
                self.open_fingers(0.0)
            return
        self._opening, self._open_s, self._open_turn = None, {}, {}
        ch_ = scene.OFFER.get(name, {}).get('chain')
        self.tb.given_chain = None if ch_ is None else (ch_, scene.OFFER[name]['thumb_axis'])
        if ch_ is not None:   # 23/12: the grip solved beforehand on the skin
            self.tb.fingers(d, m, palm, Rh, 'hold')
            if FINGER_OPEN_S > 0.0:
                self._grip_pts = {f: np.array([Rh.T @ (q - palm) for q in v]) for f, v in self.tb.chain_pts.items()}
            return
        post = scene.hand_posture(name).replace('_l', '')
        # 'pinch' closes like 'side' (each phalanx until it touches the object), the object at the thumb-index tips (skin_grip_delta):
        # the KUKA twin's 'pinch' only rested the object on the finger pads, the fingers stayed open
        self.tb.grip = {'power': 'side', 'pinch': 'side'}.get(post, 'support')
        o = scene.OFFER.get(name, {})
        fc = GR.FINGER_CURLS.get(o.get('pose')) if o.get('skin') else None
        self.tb.finger_curls = None
        if fc is not None:   # 2/12: the offer's pose (the user's pictures): its grip and each finger's curl
            self.tb.grip, self.tb.finger_curls = fc['grip'], fc['curls']
        gp = o.get('grip')   # 2/12: the thumb closes on the grip point (grips.py), not at a fixed angle
        self.tb.thumb_inplane = post == 'power'   # 10/12 (the user): in a fist the thumb along the hand's plane (twin_body)
        self.tb.thumb_target = None if gp is None or (post not in ('power', 'pinch') and o.get('pose') not in ('cupped', 'onfingers')) \
            else palm + Rh @ np.asarray(gp, float)
        # 10/12/2026 (the user: "the thumb still moves a lot"): the thumb's target, once pushed out of the object, is kept in the hand's
        # frame for the whole offer (a grip does not change while the arm carries it); re-solved at every refine it jumped by cm
        tkey = (name, o.get('pose'), o.get('side'), None if gp is None else tuple(np.round(np.asarray(gp, float), 4)))
        tl = getattr(self, '_thumb_local', None)
        thumb_frozen = self.tb.thumb_target is not None and tl is not None and tl[0] == tkey
        if thumb_frozen:
            self.tb.thumb_target = palm + Rh @ tl[1]
        if not hasattr(self, '_obj_pts'):
            self._obj_pts = {}
        if name not in self._obj_pts:
            self._obj_pts[name] = scene.object_points(name, 500)   # 2/12: 150 let a phalanx slip between the points (9-12 mm into the object)
        b = m.body(name).id
        mujoco.mj_kinematics(m, d)
        self.tb.obj_world_verts = self._obj_pts[name] @ d.xmat[b].reshape(3, 3).T + d.xpos[b]
        self.tb.fingers(d, m, palm, Rh, 'hold', obj_group=OBJ_GROUP)
        # 2/12, 15:10: the thumb aimed straight at its target on the object went into it with its first phalanx (9-12 mm): while a thumb
        # phalanx is inside the object, the target moves out of the surface (5 mm along the phalanx's way out) and the hand closes again
        if self.tb.thumb_target is not None and not thumb_frozen:
            from scipy.spatial import cKDTree
            V = self.tb.obj_world_verts
            tr = cKDTree(V)
            for _ in range(6):
                worst, out = 0.0, None
                for n_ in ('f_thumb_0', 'f_thumb_1', 'f_thumb_2'):
                    a_, b_, r_ = self.tb.fsegs.get(n_, (None, None, None))
                    if a_ is None:
                        continue
                    q = a_ + np.linspace(0.0, 1.0, 7)[:, None] * (b_ - a_)
                    dd, ii = tr.query(q)
                    k_ = int(np.argmin(dd))
                    if r_ - dd[k_] > worst:
                        worst, out = r_ - dd[k_], q[k_] - V[ii[k_]]
                if worst < 0.0015 or out is None:
                    break
                n_out = out / max(fnorm(out), 1e-9)
                self.tb.thumb_target = np.asarray(self.tb.thumb_target, float) + 0.005 * n_out
                self.tb.fingers(d, m, palm, Rh, 'hold', obj_group=OBJ_GROUP)
            self._thumb_local = (tkey, Rh.T @ (np.asarray(self.tb.thumb_target, float) - palm))
        if FINGER_OPEN_S > 0.0:
            self._grip_pts = {f: np.array([Rh.T @ (q - palm) for q in v]) for f, v in self.tb.chain_pts.items()}

    @staticmethod
    def finger_points(g, o, s):
        """The finger's joints (hand frame) s of the way from the grip g to open o."""
        w = s * s * (3.0 - 2.0 * s)
        pts = [g[0] + w * (o[0] - g[0])]
        for k in range(3):
            a, b = g[k + 1] - g[k], o[k + 1] - o[k]
            la, lb = max(fnorm(a), 1e-9), max(fnorm(b), 1e-9)
            v = (1.0 - w) * a / la + w * b / lb
            pts.append(pts[-1] + v * ((1.0 - w) * la + w * lb) / max(fnorm(v), 1e-9))
        return pts

    def gripper_near(self, f, reach=0.03):
        """The robot's colliding geoms within reach of the finger's bones, wherever it opens (its length)."""
        m, d = self.m, self.d
        p = self.tb.chain_pts[f][0]
        L = float(np.sum([fnorm(b - a) for a, b in zip(self.tb.chain_pts[f], self.tb.chain_pts[f][1:])])) + reach
        if not hasattr(self, '_robot_geoms'):
            k = self.finger_geoms[f][0]
            self._robot_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] in self.robot_bodies
                                 and (m.geom_contype[g] & m.geom_conaffinity[k] or m.geom_contype[k] & m.geom_conaffinity[g])]
        return [g for g in self._robot_geoms if fnorm(d.geom_xpos[g] - p) - m.geom_rbound[g] < L]

    def finger_clearance(self, f, pts, near, far=0.03):
        """Signed distance (m, at most far) of the finger, its joints at pts, from the robot geoms near; d's geoms are left as they were."""
        m, d, best = self.m, self.d, far
        if not near:
            return best
        for k in range(3):
            self.tb._seg(d, f'f_{f}_{k}', pts[k], pts[k + 1])
        for x in self.finger_geoms.get(f, []):
            i = m.body_mocapid[m.geom_bodyid[x]]
            Rb = Rotation.from_quat(d.mocap_quat[i][[1, 2, 3, 0]]).as_matrix()
            old = d.geom_xpos[x].copy(), d.geom_xmat[x].copy()
            d.geom_xpos[x] = d.mocap_pos[i] + Rb @ m.geom_pos[x]
            d.geom_xmat[x] = (Rb @ Rotation.from_quat(m.geom_quat[x][[1, 2, 3, 0]]).as_matrix()).ravel()
            for g in near:
                best = min(best, float(mujoco.mj_geomDistance(m, d, x, g, far, None)))
            d.geom_xpos[x], d.geom_xmat[x] = old
        return best

    def open_fingers(self, dt):
        """22/12: the giver's fingers from the grip to open in FINGER_OPEN_S, each bone turning at its fixed length; a finger pressed by
        the robot over FINGER_GIVE_N goes back until it is free."""
        grip, op, palm, Rh = self._opening
        force, self._finger_n = getattr(self, '_finger_n', {}), {}
        if FINGER_AVOID and not hasattr(self, 'finger_geoms'):
            self.finger_geoms, self.finger_soft = {}, finger_spring_soft(self.m, self.robot_bodies)
            for x in range(self.m.ngeom):
                n_ = self.m.body(self.m.geom_bodyid[x]).name
                if n_.startswith('pb_f_') and (self.m.geom_contype[x] or self.m.geom_conaffinity[x]):
                    self.finger_geoms.setdefault(n_.split('_')[2], []).append(x)
        for f, o in op.items():
            s = self._open_s.get(f, 0.0)
            if FINGER_AVOID:
                if force.get(f, 0.0) <= 0.0:
                    for g in self.finger_geoms.get(f, []):
                        self.m.geom_solref[g] = self.finger_soft
                turn = self._open_turn.get(f, (0.0, 0.0))
                near, curl = self.gripper_near(f), grip[f][-1] - o[-1]
                place = lambda c: [palm + Rh @ q for q in finger_turned(self.finger_points(grip[f], o, c[0]), curl, c[1], c[2])]
                if dt > 0.0:
                    s, *turn = open_step((s, *turn), lambda c: self.finger_clearance(f, place(c), near), dt)
                    self._open_turn[f] = tuple(turn)
            else:
                s = float(np.clip(s + (-1.0 if force.get(f, 0.0) > FINGER_GIVE_N else 1.0) * dt / FINGER_OPEN_S, 0.0, 1.0))
            self._open_s[f] = s
            pts = place((s, *turn)) if FINGER_AVOID else [palm + Rh @ q for q in self.finger_points(grip[f], o, s)]
            self.tb.chain_pts[f] = pts
            for k in range(3):
                self.tb._seg(self.d, f'f_{f}_{k}', pts[k], pts[k + 1])
        self.tb.skin_hands(self.d, getattr(self.tb, 'side_now', 'l'), palm, Rh)

    def _on_gripper_cmd(self, msg):
        """10/12/2026: the Franka Hand command; GRASP_SIM_GRIP_DEBUG=1 logs, at each close, the state of the objects in play (contacts on,
        asleep, welded, distance from the TCP): the cup was crossed by the fingers in the twin and not in test_dita_tazza.py"""
        if msg.data and not self.close and os.environ.get('GRASP_SIM_GRIP_DEBUG', '0') == '1':
            try:
                m, d = self.m, self.d
                s_ = m.site('hand_tcp_site').id
                tcp = d.site_xpos[s_]
                rows = []
                for n, g in self.obj_geoms.items():
                    b = m.geom_bodyid[g[0]]
                    dist = float(fnorm(d.xpos[b] - tcp))
                    if dist < 0.3:
                        Ro = d.xmat[b].reshape(3, 3)
                        Rt = d.site_xmat[s_].reshape(3, 3)
                        pl = Ro.T @ (tcp - d.xpos[b])                 # the TCP in the object frame
                        cl = Ro.T @ Rt[:, 1]                          # the fingers' closing axis in the object frame
                        rr = float(np.hypot(pl[0], pl[1]))
                        rad = abs(float(cl[:2] @ pl[:2])) / max(rr * float(np.linalg.norm(cl[:2])), 1e-9)
                        rows.append(f'{n}: contype {int(m.geom_contype[g[0]])}/{int(m.geom_conaffinity[g[0]])}, asleep {n in self.asleep}, '
                                    f'gravcomp {float(m.body_gravcomp[b]):.0f}, {100 * dist:.1f} cm from the TCP; TCP in the object: '
                                    f'r {100 * rr:.1f} cm, z {100 * pl[2]:.1f} cm, closing axis . radial {rad:.2f}, closing axis z {cl[2]:+.2f}')
                self.grip_dbg_t = [d.time + dt for dt in (0.05, 0.15, 0.3, 0.6)]   # 10/12: the fingers' contacts after the close
                ax = float(np.degrees(np.arctan2(pl[1], pl[0]))) if rows else float('nan')
                rows.append(f'TCP azimuth from the handle (object +x) {ax:.0f} deg')
                if self.welded is not None:   # 22/12 diag: the object's true box in the tool (across, closing, approach) and in the base
                    b = m.body(self.welded[1]).id
                    V = scene.object_points(self.welded[1], 500) @ d.xmat[b].reshape(3, 3).T + d.xpos[b]
                    Rt = d.site_xmat[s_].reshape(3, 3)
                    q = (V - tcp) @ Rt
                    pr = lambda v, k: '/'.join(f'{k * float(x):.1f}' for x in v)
                    rows.append(f'BOX in the tool {pr(q.min(0), 100)} .. {pr(q.max(0), 100)} cm; base: centre {pr(0.5 * (V.min(0) + V.max(0)), 1000)} '
                                f'tcp {pr(tcp, 1000)} palm {pr(d.xpos[self.handbody[self.welded[0]]], 1000)} mm')
                self.get_logger().warn(f'GRIP DEBUG close: held {self.held!r} attached {self.attached!r} last {self.last_object!r} '
                                       f'welded {self.welded} pinned None | ' + '; '.join(rows))
            except Exception as e:
                self.get_logger().warn(f'GRIP DEBUG failed: {e}')
        if msg.data and not self.close:   # 13/12: a new grasp with the Franka Hand's own force and speed
            self.grip_force, self.grip_speed = self.grasp_force, scene.GRIPPER_SPEED_M_S
        elif not msg.data and self.close and self.grip_force == self.grasp_force:
            self.grip_force = scene.GRASP_FORCE_N
        self.close = msg.data

    def _on_gripper_force(self, msg):
        """13/12: [force N, speed m/s] of the Franka Hand (the brain's give: a lighter grip, a slow opening)."""
        if len(msg.data) >= 2:
            self.grip_force, self.grip_speed = float(msg.data[0]), max(1e-3, float(msg.data[1]))
            self.get_logger().info(f'Franka Hand: force {self.grip_force:.0f} N, speed {self.grip_speed:.2f} m/s')

    def _on_r2h_grab(self, msg):
        """13/12 robot-to-human: the receiver's hand takes the object the robot holds, where it is (a soft weld to the hand body at
        the present relative pose: no jump), or lets it go."""
        m, d = self.m, self.d
        if not msg.data:
            if self.r2h is not None:
                d.eq_active[self.r2h[0]] = 0
                self.get_logger().info(f'R2H: the hand lets go of the {self.r2h[1]}')
            self.r2h = None
            return
        name = self.last_object
        if not name or self.r2h is not None:
            return
        posture = scene.hand_posture(name)
        e, b, bo = self.grip_eq[(posture, name)], self.handbody[posture], m.body(name).id
        Rb = d.xmat[b].reshape(3, 3)
        p_rel = Rb.T @ (d.xpos[bo] - d.xpos[b])
        R_rel = Rb.T @ d.xmat[bo].reshape(3, 3)
        m.eq_data[e][:] = np.r_[np.zeros(3), p_rel, scene.matrix_quat(R_rel), 1.0]
        d.eq_active[e] = 1
        self.r2h = (e, name)
        self.get_logger().info(f'R2H: the hand takes the {name} ({100 * float(fnorm(p_rel)):.1f} cm from the palm body)')

    def pinch_force(self):
        """22/12: the force BOTH fingers put on the offered object: the smaller of the two normal forces [N], 0 with the gripper open."""
        name = getattr(self, 'last_object', None)
        if not self.close or not name:
            return 0.0
        m, d = self.m, self.d
        bo, fb = m.body(name).id, (m.body('fr3_leftfinger').id, m.body('fr3_rightfinger').id)
        f, f6 = [0.0, 0.0], np.zeros(6)
        for i in range(d.ncon):
            b = (int(m.geom_bodyid[d.contact[i].geom1]), int(m.geom_bodyid[d.contact[i].geom2]))
            if bo in b:
                for k in (0, 1):
                    if fb[k] in b:
                        mujoco.mj_contactForce(m, d, i, f6)
                        f[k] += abs(float(f6[0]))
        return min(f)

    def grip_dbg_tick(self):
        """10/12/2026 (GRASP_SIM_GRIP_DEBUG): at the times set by a close, what the Franka fingers touch (geom, body, normal force) and the
        finger opening: the cup closed at 41-47 mm and was let go 0.3 s later"""
        ts = getattr(self, 'grip_dbg_t', None)
        if not ts or self.d.time < ts[0]:
            return
        ts.pop(0)
        m, d = self.m, self.d
        fb = {m.body('fr3_leftfinger').id, m.body('fr3_rightfinger').id}
        out, f6 = [], np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if b1 in fb or b2 in fb:
                fing, oth = (c.geom1, c.geom2) if b1 in fb else (c.geom2, c.geom1)
                mujoco.mj_contactForce(m, d, i, f6)
                out.append(f'{mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[fing])}->'
                           f'{mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, oth) or oth}/'
                           f'{mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[oth])} {abs(f6[0]):.0f}N')
        w = sum(float(d.qpos[m.jnt_qposadr[m.joint(j).id]]) for j in scene.FINGERS)
        self.get_logger().warn(f'GRIP DEBUG +{len(ts)}: opening {1000 * w:.1f} mm, finger contacts: ' + ('; '.join(out) or 'none'))

    def sleep_parked(self):
        d, m = self.d, self.m
        live = {self.attached, self.held, self.last_object, None}
        for n, g in self.obj_geoms.items():
            a, v = self.obj_q[n], self.obj_v[n]
            b = m.geom_bodyid[g[0]]
            if n in live:
                if n in self.asleep:
                    m.geom_contype[g], m.geom_conaffinity[g] = self.coll0[n]
                    m.body_gravcomp[b] = 1.0 if getattr(self, '_held_mask', None) and self._held_body == b else 0.0   # 23/12: carried by the person
                    self.asleep.discard(n)
                continue
            if n not in self.asleep:
                if fnorm(d.qpos[a:a + 3] - self.parked[n][:3]) > 0.05 and d.qpos[a + 2] > scene.FLOOR_Z + 0.3:
                    continue   # still in the scene (fell on the table): physics until the scenario parks it
                m.geom_contype[g], m.geom_conaffinity[g] = 0, 0
                m.body_gravcomp[b] = 1.0   # weightless and untouched: it stays where it is parked, no work per step
                d.qpos[a:a + 7], d.qvel[v:v + 6] = self.parked[n], 0.0
                self.asleep.add(n)

    def choose_hand(self, palm, Rh):
        """2/12 (the user: "I offer without turning the wrist all the way; when I would have to, I use the other hand, which being
        mirrored does not need it"): at the start of an offer, the hand whose wrist needs the least turn past its ranges for this palm
        pose (twin_body.arm_cost, each side with its own hand), kept for the whole offer. The left hand is the right one mirrored: the
        hand body's posture and the object in it mirrored too, and grasp_sim told (its tracker sees that hand). A way of offering given by
        grasp_sim (GRASP_SIM_OFFERS) keeps its hand."""
        import json as _json
        name = self.held or self.last_object
        given = scene.OFFER.get(name, {}) if name else {}
        # 2/12: the hand comes with the orientation grasp_sim gave (a right hand's frame on the left hand showed its back)
        self.tb.force_side = given.get('side', 'r')
        return
        self.tb.force_side = None
        self.tb.side = None
        self.tb.pose(self.d, self.tb_torso, getattr(self, 'tb_facing', np.array([0.0, 1.0])), palm, Rh, 'hold')   # the shoulders of this offer
        sh = getattr(self.tb, 'shoulders', None)
        if sh is None:
            return
        wr = palm + Rh @ np.array([-0.075, 0.0, 0.0])
        cost = {sd: TB.arm_cost(sh[0] if sd == 'l' else sh[1], wr, Rh, sd, TB.L['upper'], TB.L['fore']) for sd in 'lr'}
        side = 'l' if cost['l'] + 0.05 < cost['r'] else 'r'   # the right hand unless the left is clearly more comfortable
        self.tb.force_side = side
        if not name:
            return
        base = {k: v for k, v in given.items() if k != 'src'}
        post = scene.hand_posture(name).replace('_l', '') if not base else base['posture'].replace('_l', '')
        t, R = (np.asarray(base['t'], float), np.asarray(base['R'], float)) if base else scene.object_in_hand(name)
        if base.get('side') == 'l':   # back to the right hand's placement
            M = np.diag([1.0, -1.0, 1.0])
            t, R = M @ t, M @ R @ M
        if side == 'l':
            M = np.diag([1.0, -1.0, 1.0])
            t, R, post = M @ t, M @ R @ M, post + '_l'
        o = dict(posture=post, palm=base.get('palm', 'SIDE'), t=np.asarray(t).tolist(), R=np.asarray(R).tolist(),
                 mode=base.get('mode', 'natural'), side=side, src='world')
        scene.OFFER[name] = o
        self.grip[name] = (np.asarray(t, float), np.asarray(R, float))
        self.offer_pub.publish(String(data=_json.dumps(dict(o, object=name))))
        self.get_logger().info(f'offer of {name}: {"left" if side == "l" else "right"} hand (wrist past its ranges: left '
                               f'{np.degrees(cost["l"]):.0f} deg, right {np.degrees(cost["r"]):.0f} deg)')

    def person_back(self):
        """2/12 (the user: "only the hand over the table, not the body"): the library poses lean towards the hand; when the chest or the
        head passes the table's edge the standing point moves back, smoothly (half the excess per pose). True if it moved."""
        d, m = self.d, self.m
        mujoco.mj_kinematics(m, d)
        edge = scene.TABLE['pos'][1] - scene.TABLE['half'][1] - 0.01
        fy = -9.0
        for g in self.tb_front_geoms:
            Rg = d.geom_xmat[g].reshape(3, 3)
            fy = max(fy, float(d.geom_xpos[g][1] + np.abs(Rg[1, :]) @ m.geom_size[g]))
        if fy > edge:
            self.tb_torso[1] -= (0.5 if getattr(self, 'tb_settled', None) is not self.tb_torso else 0.2) * (fy - edge)
            return True
        return False

    def filter_hand(self, hand, tau=0.08):
        """2/12 (the user: "the palm changes position every 0.3 s; filter the measures so that it does not jump"): the commanded hand
        through a critically damped filter (two first-order stages of tau, simulated time): the real tremor kept, the joins of the noise
        segments and the 30 Hz steps smoothed. A new offer (a jump over 0.25 m) starts the filter on it."""
        p, R = np.asarray(hand[0], float), np.asarray(hand[1], float)
        q = np.asarray(scene.matrix_quat(R), float)
        t = float(self.d.time)
        f = getattr(self, 'hand_f', None)
        if f is None or fnorm(p - f[0][0]) > 0.25 or t < f[2]:
            self.hand_f = ([p.copy(), p.copy()], [q.copy(), q.copy()], t)
            return hand
        (p1, p2), (q1, q2), t0 = f
        a = 1.0 - np.exp(-max(t - t0, 0.0) / tau)
        if q @ q1 < 0.0:
            q = -q
        p1 = p1 + a * (p - p1)
        p2 = p2 + a * (p1 - p2)
        q1 = q1 + a * (q - q1)
        q1 /= fnorm(q1)
        q2 = q2 + a * (q1 - q2) if q1 @ q2 >= 0.0 else q2 + a * (-q1 - q2)
        q2 /= fnorm(q2)
        self.hand_f = ([p1, p2], [q1, q2], t)
        return (p2.copy(), scene.quat_matrix(q2))

    def within_reach(self, palm, R):
        """2/12 (the user: "the arm stretches unnaturally"): the hand no farther from the reaching shoulder than the arm reaches (97 % of
        upper arm + forearm to the wrist, the wrist 7.5 cm behind the palm): a person cannot hold the object farther away."""
        if self.tb is None or getattr(self.tb, 'side', None) is None:
            return palm
        sh = self.d.mocap_pos[self.tb.ids[f'delt_{self.tb.side}']]
        wr = palm + R @ np.array([-0.075, 0.0, 0.0])
        if getattr(self.tb, 'sagittal', False):
            # 2/12: the wrist where an arm with its upper arm in the sagittal plane (raised forward only) can put it, nearest the target
            fc = getattr(self, 'tb_facing', np.array([0.0, 1.0]))
            up_ = np.array([0.0, 0.0, 1.0])
            med_ = -(1.0 if self.tb.side == 'l' else -1.0) * fcross(up_, np.r_[fc, 0.0])
            _, wr2, _ = TB.sagittal_arm(sh, np.r_[fc, 0.0], up_, wr, TB.L['upper'], TB.L['fore'], medial=med_)
            palm = palm + (wr2 - wr)
            return self.out_of_body(palm, R)
        v = wr - sh
        n = float(fnorm(v))
        lim = (0.98 if getattr(self, 'person_cmd', None) is not None else 0.82) * (TB.L['upper'] + TB.L['fore'])   # the elbow bent, the upper arm near the body (the user, 2/12)
        if n > lim:
            palm = palm - (n - lim) * v / n
        return self.out_of_body(palm, R)

    def hand_and_object_points(self, R):
        """2/12, 11:00: points (hand frame) and their radii of what the person holds out: the palm's skin, the fingers (twin_body's
        phalanges of the last pose, with the skin's radius) and the held object (its surface, as placed in the hand)."""
        side = 'l' if (getattr(self.tb, 'side', None) == 'l') else 'r'
        key = ('pts', side, self.attached)
        cache = getattr(self, '_hop', {})
        self._hop = cache
        if key not in cache:
            Vp = GR.palm_skin()[0][::3] * (np.array([1.0, -1.0, 1.0]) if side == 'l' else 1.0)
            P, rad = [Vp], [np.zeros(len(Vp))]
            if self.attached and self.attached in self.grip:
                t, Rg = self.grip[self.attached]
                Vo = scene.object_points(self.attached, 120) @ np.asarray(Rg).T + np.asarray(t)
                P.append(Vo)
                rad.append(np.zeros(len(Vo)))
            cache[key] = (np.vstack(P), np.concatenate(rad))
        P, rad = cache[key]
        # the fingers of the last pose, in the hand frame of that pose
        pp = getattr(self.tb, 'palm_pose', None)
        if pp is not None and getattr(self.tb, 'fsegs', None):
            F, Fr = [], []
            for a, b, r in self.tb.fsegs.values():
                for u in (0.5, 1.0):
                    F.append((a + u * (b - a) - pp[0]) @ pp[1])
                    Fr.append(r)
            P, rad = np.vstack([P, np.asarray(F)]), np.concatenate([rad, np.asarray(Fr)])
        return P, rad

    def out_of_body(self, palm, R=None):
        """2/12 (the user: "the hand cannot go through the person's body, nor the object"): the palm pushed out of the torso, the legs
        and the free arm (twin_body's capsules of the last pose) by half the hand's thickness + the held object's radius."""
        tb = self.tb
        side = getattr(tb, 'side', None)
        if not getattr(tb, 'segs', None) or side is None:
            return palm
        caps = [tb.segs[0]]   # the torso (twin_body.pose: the first one)
        other = 'r' if side == 'l' else 'l'
        named = getattr(tb, 'seg_named', {})
        caps += [named[n] for n in (f'upper_arm_{other}', f'forearm_{other}', 'thigh_l', 'thigh_r', 'shin_l', 'shin_r', 'hang_hand')
                 if n in named]
        if R is not None:
            # 2/12, 11:00 (the user: "my hand cannot go into my body, nor the object"): every point of the palm's skin, the fingers and
            # the held object out of the torso, the legs, the free arm and its hand (twin_body's capsules), 1 cm clear: the hand moved
            # by the deepest one's push, repeated
            P, rad = self.hand_and_object_points(np.asarray(R, float))
            for _ in range(4):
                W_ = palm + P @ np.asarray(R, float).T
                push = np.zeros(3)
                for a, b, r in caps:
                    ab = b - a
                    t = np.clip((W_ - a) @ ab / max(ab @ ab, 1e-12), 0.0, 1.0)
                    q = a + t[:, None] * ab
                    v = W_ - q
                    dn = fnorm(v, axis=1)
                    pen = (r + rad + 0.01) - dn
                    i = int(np.argmax(pen))
                    if pen[i] > 0.0:
                        vv = v[i] if dn[i] > 1e-6 else np.array([0.0, 1.0, 0.0])
                        p_ = pen[i] * vv / max(fnorm(vv), 1e-9)
                        if fnorm(p_) > fnorm(push):
                            push = p_
                if fnorm(push) < 1e-4:
                    break
                palm = palm + push
            return palm
        margin = 0.035
        if self.attached and self.attached in self.obj_geoms:
            g = self.obj_geoms[self.attached]
            margin += float(np.max(self.m.geom_rbound[g]))
        for _ in range(3):
            moved = False
            for a, b, r in caps:
                ab = b - a
                t = float(np.clip((palm - a) @ ab / max(ab @ ab, 1e-12), 0.0, 1.0))
                q = a + t * ab
                v = palm - q
                dn = float(fnorm(v))
                if dn < r + margin:
                    vv = v if dn > 1e-6 else np.array([0.0, 1.0, 0.0])
                    palm = q + (r + margin) * vv / max(fnorm(vv), 1e-9)
                    moved = True
            if not moved:
                break
        return palm

    def on_offer(self, msg):
        import json as _json
        o = _json.loads(msg.data)
        if o.get('src') == 'world':
            return   # our own choice of the hand
        o['src'] = 'grasp_sim'
        name = o.pop('object')
        self.overlay['offer'] = f"{name}, {o.get('mode', '')}, {'left' if o.get('side') == 'l' else 'right'} hand"
        self.get_logger().info(f"OFFER {time.strftime('%H:%M:%S')} sim {self.d.time:.1f} s: {self.overlay['offer']}")
        with self.lock:
            scene.OFFER[name] = o
            self.grip[name] = (np.asarray(o['t'], float), np.asarray(o['R'], float))

    def skin_gap(self, at):
        """11/12 (the user: "does the hand really mirror the hand in the scene? in the videos it did not seem to bump"): how far the
        VISIBLE skin is from this contact of the physical hand (the two are posed apart: twin_body)."""
        try:
            if getattr(self, '_skin_scn', None) is None:
                self._skin_scn = mujoco.MjvScene(self.m, maxgeom=20000)
            mujoco.mjv_updateSkin(self.m, self.d, self._skin_scn)
            V = np.array(self._skin_scn.skinvert).reshape(-1, 3)
            return f'the visible skin {1000 * float(np.linalg.norm(V - at[0], axis=1).min()):.0f} mm from the contact (overlap {-1000 * at[1]:.0f} mm)'
        except Exception as error:  # noqa: BLE001
            return f'visible skin unknown ({error})'

    def body_points(self, bodies, near=None, radius=0.25, n=600):
        """Surface points (with a radius) of the collidable geoms of these bodies, within radius of near."""
        m, d, V, r, rng = self.m, self.d, [], [], np.random.default_rng(0)
        for g in range(m.ngeom):
            if int(m.geom_bodyid[g]) not in bodies or not (m.geom_contype[g] or m.geom_conaffinity[g]):
                continue
            R, p, t, s = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g], m.geom_type[g], m.geom_size[g]
            if near is not None and fnorm(p - near) > radius + float(m.geom_rbound[g]):
                continue
            if t == mujoco.mjtGeom.mjGEOM_MESH:
                k = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
                f = m.mesh_face[m.mesh_faceadr[k]:m.mesh_faceadr[k] + m.mesh_facenum[k]]
                T = v[f].astype(float)
                ar = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1)
                i = rng.choice(len(f), n, p=ar / ar.sum())
                q, rr = (T[i] * rng.dirichlet((1, 1, 1), n)[:, :, None]).sum(1), 0.0
            elif t == mujoco.mjtGeom.mjGEOM_CAPSULE:
                q, rr = np.c_[np.zeros((9, 2)), np.linspace(-s[1], s[1], 9)], float(s[0])
            elif t == mujoco.mjtGeom.mjGEOM_CYLINDER:
                a, z = rng.uniform(0, 2 * np.pi, n), rng.uniform(-s[1], s[1], n)
                k = np.where(rng.random(n) < 0.6, 1.0, np.sqrt(rng.random(n)))
                z = np.where(k < 1.0, np.sign(z) * s[1], z)
                q, rr = np.c_[k * s[0] * np.cos(a), k * s[0] * np.sin(a), z], 0.0
            elif t == mujoco.mjtGeom.mjGEOM_BOX:
                q = rng.uniform(-1, 1, (n, 3))
                i = rng.integers(0, 3, n)
                q[np.arange(n), i] = np.sign(q[np.arange(n), i])
                q, rr = q * s, 0.0
            else:   # sphere, ellipsoid
                q = rng.normal(size=(n, 3))
                q = q / np.linalg.norm(q, axis=1)[:, None] * (s if t == mujoco.mjtGeom.mjGEOM_ELLIPSOID else s[0])
                rr = 0.0
            V.append(q @ R.T + p)
            r.append(np.full(len(q), rr))
        return (np.vstack(V), np.concatenate(r)) if V else (np.zeros((0, 3)), np.zeros(0))

    def force_log(self, b1, b2, fc, dist):
        """22/12 diag (GRASP_SIM_FORCE_LOG=file, read-only): every robot-hand contact over 0.5 N: how deep, how far the finger is open,
        how fast the giver's hand and the gripper move (finite differences over the last 5 ms)."""
        m, d = self.m, self.d
        st = getattr(self, '_fl', None)
        palm = np.array(self.hand[0], float) if getattr(self, 'hand', None) is not None else np.full(3, np.nan)
        tcp = d.site_xpos[m.site('hand_tcp_site').id].copy()
        if st is None or d.time - st[0] >= 0.005:
            dt = d.time - st[0] if st is not None else np.nan
            v = (fnorm(palm - st[1]) / dt, fnorm(tcp - st[2]) / dt) if st is not None and dt < 0.02 else (np.nan, np.nan)
            self._fl = st = (d.time, palm, tcp, v)
        n1, n2 = m.body(b1).name, m.body(b2).name
        f = next((n.split('_')[2] for n in (n1, n2) if n.startswith('pb_f_')), '')
        FORCE_LOG.write(f"{d.time:.4f} {n1} {n2} {fc:.1f} {1000 * dist:.2f} {getattr(self, '_open_s', {}).get(f, -1.0):.2f} "
                        f"{int(getattr(self, '_opening', None) is not None)} {st[3][0]:.3f} {st[3][1]:.3f} {int(self.close)}\n")

    def physics_hold(self, posture, hand):
        """GRASP_SIM_PHYSICS: the held object on a soft weld to the hand body (placed once, when the person takes it), released when
        the person lets go; the robot-hand contact force measured."""
        d, m = self.d, self.m
        want = (posture, self.attached) if self.attached else None
        if want is not None and self.welded != want and (getattr(self, 'pose_turn_fast', False) or getattr(self, 'hand_vis', None) is None
                                                         or not self.pose_ready()):
            # 2/12, 13:00 (the user's screenshots 12:51:57 and 12:52:44: a cup lying on the palm, a cup stuck behind the man): the object
            # is taken only once the hand is in its pose (the palm turned up first, as a person does); welded while the hand was still
            # turning from the last offer it hit the palm and the wrist and stayed wedged. Until then it waits where it is parked
            a, v = self.obj_q[self.attached], self.obj_v[self.attached]
            d.qpos[a:a + 7], d.qvel[v:v + 6] = self.parked[self.attached], 0.0
            want = None
        if want != self.welded:
            if getattr(self, '_held_mask', None):   # 23/12: the palm as before for everything but the object it held
                for g, (ca, ct) in self._held_mask.items():
                    m.geom_conaffinity[g], m.geom_contype[g] = ca, ct
                self._held_mask = None
                m.body_gravcomp[self._held_body] = 0.0
            if self.welded is not None:
                d.eq_active[self.grip_eq[self.welded]] = 0
                oa_, wn_ = getattr(self, 'offer_angles', None), self.welded[1]   # 24/12: how it was really held when it left the hand
                if oa_ is not None and getattr(self, 'hand_angles', None) is not None:
                    ha_ = self.hand_angles[1]
                    self.get_logger().info(f'AUDIT given: {wn_} pose {scene.OFFER.get(wn_, {}).get("pose")} side {self.hand_angles[0]}, forearm supination '
                                           f'{ha_[0]:.0f}, wrist flexion {ha_[1]:.0f}, deviation {ha_[2]:.0f} at sim {d.time:.2f} s')
                # 11/12 (the user, on the videos: "it does not hit the hand: the man stretches his thumb as he lets go, and the thumb hits the
                # robot"): the giver's fingers are rigid and scripted: opening against the closed gripper they pushed with 100-5000 N and
                # tripped the FR3's reflexes. A person's fingers give way: from the release they do not push the robot until the hand is
                # 12 cm away from the gripper. Before the release every touch counts as always.
                if not STRICT_CONTACT and want is None and self.close and getattr(self, 'giver_soft', None) is None:
                    hs = set(self.handbody.values()) | getattr(self, 'tb_robot', set())
                    gs = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in hs and (m.geom_contype[g] or m.geom_conaffinity[g])]
                    self.giver_soft = (d.time, {g: (int(m.geom_contype[g]), int(m.geom_conaffinity[g])) for g in gs})
                    for g in gs:
                        m.geom_contype[g] = int(m.geom_contype[g]) & ~(ROBOT | VISUAL_HARD)
                        m.geom_conaffinity[g] = int(m.geom_conaffinity[g]) & ~(ROBOT | VISUAL_HARD)
                # 10/12/2026 (twin: cup, hammer, pen "dropped" just after closing well): the weld went off at the release but the
                # fist's body, closed round the handle, then withdrew and pulled the object out of the gripper. A person opens the
                # hand before taking it away: no contact between this hand and the object just let go for LETGO_OPEN_S
                hb_g = [g for g in range(m.ngeom) if m.geom_bodyid[g] == self.handbody[self.welded[0]]]
                self.letgo_open = (d.time + LETGO_OPEN_S, hb_g, {g: int(m.geom_conaffinity[g]) for g in hb_g},
                                   {g: int(m.geom_contype[g]) for g in hb_g})
                for g in hb_g:
                    m.geom_conaffinity[g] = int(m.geom_conaffinity[g]) & ~1
                    m.geom_contype[g] = int(m.geom_contype[g]) & ~1
            if want is not None:
                # 2/12, 12:50: the hand body first where its target is (a posture's body is parked far away until its first offer: the
                # object welded there was dragged through the palm when the body jumped in, and stuck on the back of the hand)
                hp = self.handbody_q[posture]
                mi = self.mocap[posture]
                if fnorm(d.qpos[hp:hp + 3] - d.mocap_pos[mi]) > 0.02:
                    d.qpos[hp:hp + 3], d.qpos[hp + 3:hp + 7] = d.mocap_pos[mi], d.mocap_quat[mi]
                    d.qvel[self.handbody_v[posture]:self.handbody_v[posture] + 6] = 0.0
                    mujoco.mj_kinematics(m, d)
                p_g, R_g = self.grip[self.attached]
                if not scene.OFFER.get(self.attached, {}).get('skin'):   # 2/12: grips.py places it on the visible hand already
                    p_g = p_g + self.skin_grip_delta(posture)
                b = self.handbody[posture]
                Rb = d.xmat[b].reshape(3, 3)
                a, v = self.obj_q[self.attached], self.obj_v[self.attached]
                d.qpos[a:a + 3] = d.xpos[b] + Rb @ p_g
                d.qpos[a + 3:a + 7] = scene.matrix_quat(Rb @ R_g)
                d.qvel[v:v + 6] = 0.0
                e = self.grip_eq[want]
                m.eq_data[e][:] = np.r_[np.zeros(3), p_g, scene.matrix_quat(R_g), 1.0]
                d.eq_active[e] = 1
                if scene.OFFER.get(self.attached, {}).get('rigid'):
                    # 23/12 (natural.py): the grip is solved on the real palm, hollow; its collision body is the convex hull, 1-1.5 cm above the
                    # hollow: it pushed the bottle and the handles into the fingers. Held = no contact with this palm (the robot still meets it).
                    # The person carries its weight until letting go: on the soft weld a hammer sank 28 mm into the hand
                    self._held_body = m.body(self.attached).id
                    m.body_gravcomp[self._held_body] = 1.0
                    hg = [g for g in range(m.ngeom) if m.geom_bodyid[g] == b]
                    self._held_mask = {g: (int(m.geom_conaffinity[g]), int(m.geom_contype[g])) for g in hg}
                    for g in hg:
                        m.geom_conaffinity[g], m.geom_contype[g] = int(m.geom_conaffinity[g]) & ~1, int(m.geom_contype[g]) & ~1
                self.last_object = self.attached
                # 21/12 (the user: "check at every run that the twin does it all right, offer and object"): the audit line
                self.get_logger().info(f'AUDIT object in hand: {self.attached} ({want[0]}) at sim {d.time:.2f} s')
            self.welded = want
        gs_ = getattr(self, 'giver_soft', None)
        if gs_ is not None and getattr(self, 'letgo_open', None) is None and d.time - gs_[0] > 0.5:
            tcp_ = d.site_xpos[m.site('hand_tcp_site').id]
            if d.time - gs_[0] > 4.0 or min(fnorm(d.xpos[b] - tcp_) for b in {int(m.geom_bodyid[g]) for g in gs_[1]}) > 0.12:
                for g, (ct, ca) in gs_[1].items():
                    m.geom_contype[g], m.geom_conaffinity[g] = ct, ca
                self.giver_soft = None
        lo_ = getattr(self, 'letgo_open', None)
        if lo_ is not None and d.time >= lo_[0]:
            for g in lo_[1]:
                m.geom_conaffinity[g], m.geom_contype[g] = lo_[2][g], lo_[3][g]
            self.letgo_open = None
        if self.welded is not None and d.time >= getattr(self, 'upright_t', 0.0):
            self.upright_t = d.time + 1.0 / 30.0
            self.keep_upright()
            # 2/12, 13:00: an object jammed against the body or the hand (3 cm or 25 deg off where the hand holds it) is put back in it
            e_ = self.grip_eq[self.welded]
            pn, qn = m.eq_data[e_][3:6], m.eq_data[e_][6:10]
            hb_ = self.handbody[self.welded[0]]
            Rb_ = d.xmat[hb_].reshape(3, 3)
            p_t = d.xpos[hb_] + Rb_ @ pn
            R_t = Rb_ @ scene.quat_matrix(qn)
            bo = m.body(self.welded[1]).id
            ang_ = np.degrees(np.arccos(np.clip((np.trace(R_t.T @ d.xmat[bo].reshape(3, 3)) - 1.0) / 2.0, -1.0, 1.0)))
            # 10/12/2026 (the cup crossed by the fingers: the robot pushed the cup in the fist 3 cm / 25 deg, it was put back in the
            # hand THROUGH the closing fingers, which then met nothing): never while the robot touches it or the gripper is closed
            touched = self.close or any(
                (m.geom_bodyid[c.geom1] == bo and m.geom_bodyid[c.geom2] in self.robot_bodies)
                or (m.geom_bodyid[c.geom2] == bo and m.geom_bodyid[c.geom1] in self.robot_bodies) for c in d.contact[:d.ncon])
            if (fnorm(d.xpos[bo] - p_t) > 0.03 or ang_ > 25.0) and not touched:
                a, v = self.obj_q[self.welded[1]], self.obj_v[self.welded[1]]
                d.qpos[a:a + 3], d.qpos[a + 3:a + 7], d.qvel[v:v + 6] = p_t, scene.matrix_quat(R_t), 0.0
        f6, worst = np.zeros(6), 0.0
        hands = set(self.handbody.values()) | {m.body('person').id, m.body('upper_arm').id} | getattr(self, 'tb_robot', set())
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if (b1 in self.robot_bodies and b2 in hands) or (b2 in self.robot_bodies and b1 in hands):
                mujoco.mj_contactForce(m, d, i, f6)
                fc = float(fnorm(f6[:3]))
                if FINGER_SPRING or FINGER_OPEN_S > 0.0:
                    (bp_, gp_), br_ = ((b1, c.geom1), b2) if b2 in self.robot_bodies else ((b2, c.geom2), b1)
                    np_ = m.body(bp_).name
                    if np_.startswith('pb_f_'):
                        fn_ = np_.split('_')[2]
                        self._finger_n = getattr(self, '_finger_n', {})
                        self._finger_n[fn_] = max(self._finger_n.get(fn_, 0.0), fc)
                        if FINGER_SPRING:
                            m.geom_solref[gp_] = finger_spring(m, br_)
                if FORCE_LOG is not None and fc > 0.5:
                    self.force_log(b1, b2, fc, float(c.dist))
                if fc > worst:
                    worst, who, at_ = fc, (m.body(b1).name, m.body(b2).name), (c.pos.copy(), float(c.dist))
        # 11/12/2026 (the user, watching a failed can: "the gripper bumps the can: for real it would fall"; the soft weld keeps it in
        # the hand and puts it back): the robot's push on the held object while the gripper is open, and how far it moved the object
        # from where the hand holds it -> /grasp_sim/hand_force data[2] (N), data[3] (m), the largest since the last message
        if self.welded is not None and not self.close:
            bo_ = m.body(self.welded[1]).id
            for i in range(d.ncon):
                c = d.contact[i]
                b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
                if (b1 == bo_ and b2 in self.robot_bodies) or (b2 == bo_ and b1 in self.robot_bodies):
                    mujoco.mj_contactForce(m, d, i, f6)
                    fb_ = float(fnorm(f6[:3]))
                    self.bump_max = max(getattr(self, 'bump_max', 0.0), fb_)
                    if fb_ >= 3.0 and d.time - getattr(self, '_touch_log_t', -9.0) > 1.0:
                        # 21/12 diag: where the open gripper is when it first meets the object (off the centre along the closing, turned)
                        self._touch_log_t = d.time
                        st_ = m.site('hand_tcp_site').id
                        Rt_, dp_ = d.site_xmat[st_].reshape(3, 3), d.xpos[bo_] - d.site_xpos[st_]
                        cl_ = d.xmat[bo_].reshape(3, 3).T @ Rt_[:, 1]
                        self.get_logger().info(f'TOUCH {fb_:.0f} N on {m.body(bo_).name}: the object is {100 * float(dp_ @ Rt_[:, 1]):+.1f} cm along the '
                                               f'closing, {100 * float(dp_ @ Rt_[:, 0]):+.1f} across, {100 * float(dp_ @ Rt_[:, 2]):+.1f} along the approach; '
                                               f'closing axis in the object {np.round(cl_, 2).tolist()}, tool {np.degrees(np.arccos(np.clip(-Rt_[2, 2], -1, 1))):.0f} deg '
                                               f'from vertical, sim {d.time:.2f} s')
                    if fb_ >= 30.0 and d.time - getattr(self, '_bump_log_t', -1.0) > 0.2:
                        # 12/12 diag: who pushes the held object (open gripper), where on the object, when
                        self._bump_log_t = d.time
                        rb_ = m.body(b1 if b1 != bo_ else b2).name
                        rel_ = (c.pos - d.xpos[bo_]) @ d.xmat[bo_].reshape(3, 3)
                        self.get_logger().info(f'BUMP {fb_:.0f} N: {rb_} on {m.body(bo_).name} at {np.round(100 * rel_, 1).tolist()} cm (object frame), '
                                               f'sim {d.time:.2f} s, fingers {float(d.qpos[self.finger_q[0]]) if hasattr(self, "finger_q") else -1:.3f}')
                    e_ = self.grip_eq[self.welded]
                    hb_ = self.handbody[self.welded[0]]
                    p_t = d.xpos[hb_] + d.xmat[hb_].reshape(3, 3) @ m.eq_data[e_][3:6]
                    self.push_max = max(getattr(self, 'push_max', 0.0), float(fnorm(d.xpos[bo_] - p_t)))
        if worst > 50.0 and d.time - getattr(self, 'hf_log_t', -1.0) > 0.5:
            # 10/12 v31 (ball held 4.5 cm from the hand, 1818 N): which robot body hit which person body
            self.hf_log_t = d.time
            self.get_logger().info(f'HAND FORCE {worst:.0f} N: {who[0]} - {who[1]}, sim {d.time:.2f} s, gripper {"closed" if self.close else "open"}, '
                                   + self.skin_gap(at_))
        self.hand_force_max = max(self.hand_force_max, worst)
        self.hand_force_now = worst
        self.force_n = getattr(self, 'force_n', 0) + 1
        if self.force_n % 10 == 0:   # every 10 ms: the largest robot-hand / robot-person contact force since the last message [N]
            self.hand_force_pub.publish(Float64MultiArray(data=[self.hand_force_max, float(self.d.time),
                                                                getattr(self, 'bump_max', 0.0), getattr(self, 'push_max', 0.0),
                                                                self.pinch_force()]))
            self.hand_force_max = self.bump_max = self.push_max = 0.0
            if hand is not None:   # the hand where it really is (spring, table, reach, wrist): what the tracker should see
                b = self.handbody[posture]
                q = scene.matrix_quat(d.xmat[b].reshape(3, 3))
                self.hand_actual_pub.publish(Float64MultiArray(data=[*map(float, d.xpos[b]), *map(float, q), float(d.time)]))

    def pose_hand(self):
        """2/12, 12:00 (the user's pictures of offer poses): the hand is set by the ANATOMICAL angles of the forearm and wrist
        (supination, flexion, deviation; grips.hand_from_angles, the elbow's hinge robust when the elbow is nearly straight) on the arm
        the person has now. During an offer's pose (grips.py: palm, pinch, end, fist): the angles that do what the pose is for, facing
        the robot, solved on its first pose and then refined a little every pose as the arm moves. Otherwise (the hand coming, going,
        empty): the commanded hand's own angles, within the ranges. 2/12, 13:00 (the user: "the palm flips back and front every
        second"): before, those moments went through twin_body's wrist clamp, whose hinge flipped with the elbow nearly straight (the
        palm's normal turned by ~150 deg in 0.3 s); now every angle moves at most 1.5 deg per pose (45 deg/s): no flip, no jump."""
        d = self.d
        sd = getattr(self.tb, 'side', None)
        if sd not in ('l', 'r') or getattr(self.tb, 'Rh_cmd', None) is None:
            return
        name = self.attached or self.held or ''
        o = scene.OFFER.get(name, {}) if name else {}
        sh, el, wr = (np.asarray(d.mocap_pos[self.tb.ids[f'{k}_{sd}']], float) for k in ('delt', 'elbow', 'wrist'))
        f = np.asarray(getattr(self, 'tb_facing', np.array([0.0, 1.0])), float)
        cur = getattr(self, 'hand_angles', None)
        if cur is None or cur[0] != sd:   # the first pose of this arm: from where the commanded hand is
            cur = (sd, GR.clip_angles(GR.angles_of(sh, el, wr, sd, self.tb.Rh_cmd, f)))
        if o.get('skin') and GR.known_pose(o.get('pose')):
            up_ = bool(o.get('upright'))
            key = (name, o.get('pose'), sd, tuple(np.round(np.asarray(o.get('stand', (0.0, 0.0)), float), 3)))
            if getattr(self, 'offer_angles', None) is None or self.offer_angles[0] != key:
                if o.get('wrist'):   # 24/12: solved with the grip for the arm at the hand-over; solved again on the resting arm it stayed at the wrist's limits all along
                    ang = tuple(float(a) for a in o['wrist'])
                else:
                    _, ang = GR.solve_hand(o['pose'], sd, sh, el, wr, f, None, upright=up_, to=GR.present_to(wr, f, sd) if GR.PRESENT and sd == 'l' else None)
                self.offer_angles = (key, ang)
                self._offer_key_t = self.d.time   # 21/12: see pose_ready
                # 2/12, 12:40 (the user's screenshot 12:35:01: the cup on a vertical palm while the hand came): a new offer starts with
                # the hand already in its pose, at the rest point where the object appears (a person turns the palm up BEFORE taking
                # the cup); before, the wrist turned 1.5 deg per pose from the last offer's fist (~2 s) with the object already in it
                self.pose_turn_fast = True   # the new pose reached quickly (6 deg per pose, 180 deg/s) but without a jump
                self.get_logger().info(f'offer of {name}: pose {o["pose"]} ({"left" if sd == "l" else "right"} hand), forearm supination '
                                       f'{ang[0]:.0f} deg, wrist flexion {ang[1]:.0f}, deviation {ang[2]:.0f}')
            # 10/12/2026 (the user: the grip decided at the start, then only the arm moves): the angles re-refined only when the
            # wrist moved 5 mm since the last refinement (27 hand poses scored each time, ~1/3 of place_person); a still arm keeps the
            # angles found. GRASP_SIM_REFINE_EVERY=1: every pose as before
            last = getattr(self, '_refine_wr', None)
            if last is None or float(fnorm(wr - last)) > 0.005 or getattr(self, 'pose_turn_fast', False):
                _, goal = GR.refine_hand(o['pose'], sd, sh, el, wr, f, self.offer_angles[1], upright=up_,
                                         to=GR.present_to(wr, f, sd) if GR.PRESENT and sd == 'l' else None)
                self.offer_angles = (self.offer_angles[0], goal)
                self._refine_wr = wr.copy()
            else:
                goal = self.offer_angles[1]
        else:
            self.offer_angles = None
            goal = GR.clip_angles(GR.angles_of(sh, el, wr, sd, self.tb.Rh_cmd, f))
        fast = getattr(self, 'pose_turn_fast', False)
        ang = GR.step_angles(cur[1], goal, 6.0 if fast else 1.5)
        if fast and max(abs(((ang[0] - goal[0] + 180.0) % 360.0) - 180.0), abs(ang[1] - goal[1]), abs(ang[2] - goal[2])) < 1.0:
            self.pose_turn_fast = False
        self.hand_angles = (sd, ang)
        self.tb.Rh_used = GR.hand_from_angles(sh, el, wr, sd, *ang, fwd=f)

    def pose_ready(self):
        """2/12, 13:10: the hand in its offer pose (grips.pose_cost under 20 deg: the palm up within 20 deg, the bar / marker / pinch
        pointing as the pose wants): only then is the object taken into it."""
        name = self.attached or ''
        o = scene.OFFER.get(name, {}) if name else {}
        sd = getattr(self.tb, 'side', None) if self.tb is not None else None
        if not o.get('skin') or not GR.known_pose(o.get('pose')):
            return True
        # 21/12/2026 (the user: "in the left fist there is no screwdriver"; 13 of 13 left-fist screwdrivers never put in the hand: the
        # arm's pose kept the cost over 20 deg, the object parked out of the scene all along): GRASP_SIM_READY_MAX_S after the offer
        # the hand takes the object in the pose it has (0 = wait for the pose, as before)
        mx = float(os.environ.get('GRASP_SIM_READY_MAX_S', '0') or 0.0)
        if mx > 0.0 and self.d.time - getattr(self, '_offer_key_t', self.d.time) >= mx:
            return True
        if sd not in ('l', 'r') or getattr(self.tb, 'Rh_used', None) is None or getattr(self, 'offer_angles', None) is None:
            return False   # the new hand not posed yet
        f = np.asarray(getattr(self, 'tb_facing', np.array([0.0, 1.0])), float)
        wr = np.asarray(self.d.mocap_pos[self.tb.ids[f'wrist_{sd}']], float)
        return GR.pose_cost(o['pose'], sd, np.asarray(self.tb.Rh_used, float), f, bool(o.get('upright')),
                            GR.present_to(wr, f, sd) if GR.PRESENT and sd == 'l' else None) < 20.0

    def keep_upright(self):
        """2/12 (the user: "a cup is offered upright"): a container (grips.UPRIGHT) stays upright whatever the wrist's ranges did to the
        hand: its weld's relative pose turned about the grip point (the thumb's) by the rotation taking its +z back to the world's up, as
        a person's wrist and fingers keep a glass level."""
        d, m = self.d, self.m
        posture, name = self.welded
        o = scene.OFFER.get(name, {})
        if not o.get('upright') or o.get('rigid'):   # rigid (23/12): held by the fingers as solved, it turns with the hand
            return
        e = self.grip_eq[self.welded]
        p_g, R_g = self.grip[name]
        b = self.handbody[posture]
        Rb = d.xmat[b].reshape(3, 3)
        z_w = Rb @ R_g[:, 2]
        up = np.array([0.0, 0.0, 1.0])
        ax = fcross(z_w, up)
        s_, c_ = float(fnorm(ax)), float(z_w @ up)
        if s_ < 1e-4 and c_ > 0:
            Q = np.eye(3)
        else:
            Q = TB.Rotation.from_rotvec(ax / max(s_, 1e-9) * np.arctan2(s_, c_)).as_matrix()
        Qh = Rb.T @ Q @ Rb                                   # the same rotation in the hand frame
        gp = np.asarray(o.get('grip') or p_g, float)
        p_n, R_n = gp + Qh @ (p_g - gp), Qh @ R_g
        m.eq_data[e][:] = np.r_[np.zeros(3), p_n, scene.matrix_quat(R_n), 1.0]
        self.upright_deg = float(np.degrees(np.arctan2(s_, c_)))

    def place_person(self, hand):
        """The giver's body (visual): torso at the table's -y side in line with the hand, the upper arm from the shoulder to the
        elbow of the hand's forearm. GRASP_SIM_PERSON=kuka: the KUKA twin's person (twin_body), at 30 Hz of simulated time."""
        d, m = self.d, self.m
        if self.tb is not None:
            if d.time < self.tb_next:
                return
            self.tb_next = d.time + 1.0 / 30.0
            # standing still: the point is chosen when the hand comes in and kept for the whole offer (the old person followed the hand's x)
            given_now = scene.OFFER.get(self.held or self.last_object, {}) if (self.held or self.last_object) else {}
            if getattr(self, 'person_cmd', None) is not None:
                c_ = self.person_cmd
                given_now, sd_c = {}, 'r' if c_[4] > 0.5 else 'l'
                if getattr(self.tb, 'force_side', None) != sd_c:
                    self.tb.force_side, self.tb.side = sd_c, None
                self.tb.sagittal, self.tb.no_step, self.tb.max_lean_deg = False, True, 8.0   # the user's elbow may leave the body
                self.tb_torso, self.tb_facing = np.array(c_[:2]), np.array(c_[2:4])
                self.tb_settled = self.tb_torso
            if self.tb_torso is not None and given_now.get('side') in ('l', 'r') and getattr(self.tb, 'force_side', None) != given_now['side']:
                # 2/12, 13:00: the offering hand of THIS offer (it was chosen only when the person was first placed: once the person
                # walked between the offers instead, a left-hand offer was made with the right arm, across the body: the humerus at its
                # limit, the hand 12 cm short, the palm unable to face up)
                self.tb.force_side = given_now['side']
                self.tb.side = None
                self.tb.sag_phi = {}
                self.hand_angles, self.offer_angles = None, None
            if self.tb_torso is not None and 'stand' in given_now:
                # 2/12, 13:00: every offer has its own standing point (offer_pose_person); the hand never leaves the scene between the
                # trials, so the first trial's point was kept for the whole run and the later hands were out of reach (19 cm short).
                # The person walks there slowly (0.3 m/s, 1 cm per pose) and turns to its facing
                goal, fgoal = np.asarray(given_now['stand'], float), np.asarray(given_now['facing'], float)
                dv = goal - self.tb_torso
                if fnorm(dv) > 1e-4:
                    self.tb_torso = self.tb_torso + dv * min(1.0, 0.01 / float(fnorm(dv)))
                fc = np.asarray(getattr(self, 'tb_facing', fgoal), float)
                fc = fc + 0.1 * (fgoal - fc)
                self.tb_facing = fc / max(float(fnorm(fc)), 1e-9)
                self.tb_settled = self.tb_torso
            if self.tb_torso is None:
                given = given_now
                if 'stand' in given:   # 2/12: the user's own offer (grasp_sim, bags): standing there, facing the robot
                    self.tb_torso = np.array(given['stand'], float)
                    self.tb_facing = np.array(given['facing'], float)
                else:
                    self.tb_torso = np.array([hand[0][0] + scene.PERSON_DX, max(scene.PERSON_Y, self.tb.stand_max_y)])
                    self.tb_facing = np.array([0.0, 1.0])
            # the arm to the hand BODY (the physical hand on its spring: it smooths the tracker's jumps as a relaxed arm), so the visible
            # hand and the one that collides are the same
            palm, Rh = np.asarray(hand[0], float), np.asarray(hand[1], float)
            # 2/12, 11:50: the arm to the COMMANDED hand made reachable (within_reach); the hand body is then sent where the arm
            # ends (hand_vis, control): the visible hand, the physical one and the wrist one thing (before: the arm to the hand body
            # and the hand body to the target, 2-7 cm apart: the object, welded to the body, sank into the visible palm)
            palm = self.within_reach(palm + getattr(self, 'body_offset', np.zeros(3)), Rh)
            d.mocap_pos[self.tb_hand], d.mocap_quat[self.tb_hand] = palm, scene.matrix_quat(Rh)
            first = getattr(self, 'tb_settled', None) is not self.tb_torso
            if first:
                self.choose_hand(palm, Rh)
            self.tb.Rh_cmd = np.asarray(Rh, float)
            for _ in range(8 if first else 1):   # a new offer: settled behind the edge before it is shown (no jump on the first frames)
                self.tb.pose(d, self.tb_torso, getattr(self, 'tb_facing', np.array([0.0, 1.0])), palm, Rh, 'hold' if self.attached else 'open')
                if not first or not self.person_back():
                    break
            self.tb_settled = self.tb_torso
            self.pose_hand()
            # the hand as the arm can hold it (twin_body: the wrist's and forearm's ranges): the hand body's target turns with it, the
            # object in it too (cell_sim.py does the same)
            self.hand_R_used = None if getattr(self.tb, 'Rh_used', None) is None else np.asarray(self.tb.Rh_used, float)
            # 2/12 (the user: "the hand came off the wrist"): the arm ends where it can (the upper arm only raised forwards, the elbow
            # within its range): the visible hand drawn at the END of the forearm, its wrist 7.5 cm behind the palm, never where the
            # target was; the hand body's target goes there too (within_reach), so the two stay together
            sd_ = getattr(self.tb, 'side', None)
            if sd_ in ('l', 'r'):
                Rv = self.hand_R_used if self.hand_R_used is not None else Rh
                palm = np.asarray(d.mocap_pos[self.tb.ids[f'wrist_{sd_}']], float) + Rv @ np.array([0.075, 0.0, 0.0])
                # 2/12, 12:10: the hand as it is now (the pose's angles) with its object and fingers out of the body: what would still go
                # into the torso, the legs or the other arm moves the next target out (half the push per pose: smooth)
                push = self.out_of_body(palm, Rv) - palm
                step_ = 0.5 * push
                if fnorm(step_) > 0.01:   # 2/12, 13:40: at most 1 cm per pose (no jump)
                    step_ = step_ * 0.01 / fnorm(step_)
                self.body_offset = 0.95 * getattr(self, 'body_offset', np.zeros(3)) + step_   # leaky: gone when not needed
                d.mocap_pos[self.tb_hand] = palm
                self.hand_vis = (palm.copy(), np.asarray(Rv, float).copy())
            self.wrap_fingers(palm)
            cp = getattr(self.tb, 'chain_pts', {})
            if sd_ in ('l', 'r') and all(k in cp for k in ('thumb', 'index', 'middle', 'ring', 'little')):
                Rv = self.hand_R_used if self.hand_R_used is not None else Rh
                lm = np.vstack([palm - Rv @ np.array([0.075, 0.0, 0.0])] + [np.asarray(cp[k]) for k in ('thumb', 'index', 'middle', 'ring', 'little')])
                self.hand_points_pub.publish(Float64MultiArray(data=[*((lm - palm) @ Rv).ravel().tolist(), float(d.time)]))
            return
        origin = np.array([hand[0][0] + scene.PERSON_DX, scene.PERSON_Y, 0.0])
        d.mocap_pos[self.person_mocap], d.mocap_quat[self.person_mocap] = origin, (1.0, 0.0, 0.0, 0.0)
        shoulder = origin + scene.PERSON_SHOULDER
        elbow = hand[0] + hand[1] @ np.asarray(scene.FOREARM['to'])
        v = elbow - shoulder
        n = max(fnorm(v), 1e-6)
        z = v / n
        x = fcross([0.0, 1.0, 0.0], z) if abs(z[1]) < 0.9 else fcross([1.0, 0.0, 0.0], z)
        x /= fnorm(x)
        d.mocap_pos[self.arm_mocap] = shoulder + 0.5 * v
        d.mocap_quat[self.arm_mocap] = scene.matrix_quat(np.column_stack([x, fcross(z, x), z]))
        m.geom_size[self.arm_geom][1] = 0.5 * n

    def publish_wrench(self):
        """The contact force on the robot and (13/12) its moment about the TCP, in the base frame, as O_F_ext_hat_K (6D, about the
        end effector) of the real FR3."""
        m, d, force, total, moment = self.m, self.d, np.zeros(6), np.zeros(3), np.zeros(3)
        tcp = d.site_xpos[self.tcp_site] if getattr(self, 'tcp_site', None) is not None else None
        if tcp is None:
            try:
                self.tcp_site = m.site('hand_tcp_site').id
                tcp = d.site_xpos[self.tcp_site]
            except KeyError:
                tcp = np.zeros(3)
        for i in range(d.ncon):
            c = d.contact[i]
            robot1, robot2 = m.geom_bodyid[c.geom1] in self.robot_bodies, m.geom_bodyid[c.geom2] in self.robot_bodies
            if robot1 == robot2:
                continue
            mujoco.mj_contactForce(m, d, i, force)
            f = c.frame.reshape(3, 3).T @ force[:3]  # contact frame -> world (= base)
            f = f if robot2 else -f
            total += f
            moment += np.cross(c.pos - tcp, f)
        msg = WrenchStamped()
        msg.header.stamp, msg.header.frame_id = self.stamp(), 'base'
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, total)
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = map(float, moment)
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
        sb = getattr(self, 'state_buf', None)
        if sb is not None:   # 9/12: the state process publishes (GRASP_SIM_STATE_PROC)
            d, nj = self.d, 9
            seq = sb[0] + 1.0
            sb[0] = seq                                   # odd: being written
            sb[1] = d.time
            sb[2:9], sb[9:11] = d.qpos[self.arm_q], d.qpos[self.finger_q]
            sb[11:18], sb[18:20] = d.qvel[self.arm_v], d.qvel[self.finger_v]
            sb[20:27], sb[27:29] = link_torque(self.m, d, self.arm_v) if TAU_LINK else d.qfrc_applied[self.arm_v], d.qfrc_applied[self.finger_v]
            sb[0] = seq + 1.0                             # even: ready
            return
        d, stamp = self.d, self.stamp()
        js = JointState(name=[*scene.JOINTS, *scene.FINGERS])
        js.header.stamp = stamp
        qa, va = d.qpos[self.arm_q].copy(), d.qvel[self.arm_v].copy()
        rng = getattr(self, '_js_rng', None) or np.random.default_rng(0)
        self._js_rng = rng
        qa, va = qa + rng.normal(0.0, JS_Q_STD), va + rng.normal(0.0, JS_DQ_STD)
        js.position = [*map(float, qa), *map(float, d.qpos[self.finger_q])]
        js.velocity = [*map(float, va), *map(float, d.qvel[self.finger_v])]
        js.effort = [*map(float, link_torque(self.m, d, self.arm_v) if TAU_LINK else d.qfrc_applied[self.arm_v]), *map(float, d.qfrc_applied[self.finger_v])]
        for pub in self.js_pubs:
            pub.publish(js)
        rt = getattr(self, 'robot_tf', None)
        if rt is not None:   # 10/12 lockstep: robot_state_publisher's /tf of these joint states (urdf_tf.py)
            out = TFMessage()
            for parent, child, p, q in rt.transforms(dict(zip(js.name, js.position))):
                tf = TransformStamped()
                tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, parent, child
                tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, p)
                tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = map(float, q)
                out.transforms.append(tf)
            self.tf_pub.publish(out)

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

    def publish_cameras(self, renderers, names=None, d=None, held=None):
        # 9/12: d / held = a snapshot (render thread, GRASP_SIM_RENDER_THREAD); default the live data as before
        d = self.d if d is None else d
        t_ = d.time
        stamp = rclpy.time.Time(seconds=int(t_), nanoseconds=int(round((t_ - int(t_)) * 1e9))).to_msg()
        for name, c in scene.CAMERAS.items():
            if names is not None and name not in names:
                continue
            r, (w, h, K) = renderers[name], scene.camera_info(name)
            pubs = self.cam_pubs[name]
            # In lockstep the simulated tracker consumes main depth and
            # CameraInfo. Render main colour whenever a listener needs it.
            colour = not COMPACT or name != 'main' or pubs['rgb'].get_subscription_count() > 0
            r.update_scene(d, camera=name)
            rgb = r.render() if colour else None
            r.enable_depth_rendering()
            if not COMPACT:
                r.update_scene(d, camera=name)
            mm = depth_mm(r.render(), self.noise[name])
            r.disable_depth_rendering()
            header = lambda: Header(stamp=stamp, frame_id=c['frame'])
            if colour:
                pubs['rgb'].publish(Image(header=header(), height=h, width=w, encoding='rgb8', step=3 * w,
                                          data=image_bytes(rgb)))
            pubs['depth'].publish(Image(header=header(), height=h, width=w, encoding='16UC1', step=2 * w,
                                        data=image_bytes(mm)))
            info = CameraInfo(header=header(), height=h, width=w, distortion_model='plumb_bob', d=[0.0] * 5,
                              k=list(map(float, K.ravel())), r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                              p=[K[0, 0], 0.0, K[0, 2], 0.0, 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 0.0, 1.0, 0.0])
            pubs['info'].publish(info)
            pubs['dinfo'].publish(info)
            if name == 'd405':
                rs = renderers.get('d405_seg', r)
                rs.enable_segmentation_rendering()
                rs.update_scene(d, camera=name)
                seg = rs.render()
                rs.disable_segmentation_rendering()
                lut = np.zeros(self.m.ngeom + 1, bool)  # geom id + 1 -> of the object (-1: background)
                on_ = held if held is not None else (self.attached or self.last_object or '')
                lut[self.obj_geoms.get(on_, np.zeros(0, int)) + 1] = True
                mask = (lut[seg[..., 0] + 1] & (seg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM))).astype(np.uint8) * 255
                self.mask_pub.publish(Image(header=header(), height=h, width=w, encoding='mono8', step=w,
                                            data=image_bytes(mask)))
                if HANDS_MASK:
                    # 12/12 (the user: "the twin's hand mask, as the KUKA's hand-object net"): the person's hand, fingers, wrist and
                    # forearm pixels on the D405 (the net's hand class), perfect; grasp_sim adds the detector's errors
                    hl = getattr(self, '_hands_lut', None)
                    if hl is None:
                        hl = np.zeros(self.m.ngeom + 1, bool)
                        for gi in range(self.m.ngeom):
                            bn_ = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_BODY, int(self.m.geom_bodyid[gi])) or ''
                            if bn_.startswith('handbody_') or (bn_.startswith('pb_') and not any(x in bn_ for x in HANDS_NOT)):
                                hl[gi + 1] = True
                        self._hands_lut = hl
                        # the bare skin (hands, neck, head), not the sweater's sleeves: the net's hand class
                        nm_ = [mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_SKIN, i) or '' for i in range(self.m.nskin)]
                        self._hands_skins = np.array([i for i, n_ in enumerate(nm_) if n_ == 'person_skin'] or list(range(self.m.nskin)), int)
                        self.get_logger().info(f'hands mask: {int(hl.sum())} geoms, skins {[nm_[i] for i in self._hands_skins]} of {nm_}')
                    # the person's visible body is a MakeHuman skin (mjOBJ_SKIN in the segmentation; near the D405 only the hand and the
                    # forearm are in view), the palm / finger geoms where they show
                    hm = ((hl[seg[..., 0] + 1] & (seg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM)))
                          | (np.isin(seg[..., 0], self._hands_skins) & (seg[..., 1] == int(mujoco.mjtObj.mjOBJ_SKIN)))).astype(np.uint8) * 255
                    self.hands_pub.publish(Image(header=header(), height=h, width=w, encoding='mono8', step=w, data=image_bytes(hm)))


def make_renderers(model):
    """The off-screen renderers of the cameras (and the D405 segmentation one), in the calling thread / process."""
    renderers = {name: mujoco.Renderer(model, c['size'][1], c['size'][0]) for name, c in scene.CAMERAS.items()}
    if model.ngeom > 254:
        # 11/11: the off-screen buffer is multisampled, also for the segmentation image: at an edge the ids of two geoms are
        # blended. Above 255 geoms (scanned objects, 826 geoms) the blend of the two colour channels is an id that does not
        # exist and mujoco.Renderer raises IndexError (run md1_s0 died at trial 3). The mask is rendered without multisampling.
        samples, model.vis.quality.offsamples = model.vis.quality.offsamples, 0
        renderers['d405_seg'] = mujoco.Renderer(model, scene.CAMERAS['d405']['size'][1], scene.CAMERAS['d405']['size'][0])
        model.vis.quality.offsamples = samples
    return renderers


def state_process(buf, names):
    """9/12 (lab Alienware, the twin at real time): the joint states (1 kHz) published by their OWN process. The physics loop
    writes time, positions, velocities and torques into shared memory under a sequence lock (seq odd while writing); this
    process publishes every new state with its stamp and the measured noise of the real joint states (FR3_LIMITS)."""
    rclpy.init()
    node = rclpy.create_node('mujoco_joint_states')
    pubs = [node.create_publisher(JointState, t, 10) for t in ('/NS_1/joint_states', '/NS_1/franka/joint_states')]
    rng = np.random.default_rng(0)
    nj = len(names)
    last = 0.0
    a = np.frombuffer(buf, dtype=np.float64)
    while rclpy.ok():
        s0 = a[0]
        if s0 == last or int(s0) % 2 == 1:
            time.sleep(0.0001)
            continue
        v = a.copy()
        if v[0] != s0 or a[0] != s0:
            continue
        last = s0
        if v[1] < 0.0:
            break
        t = float(v[1])
        pos, vel, eff = v[2:2 + nj].copy(), v[2 + nj:2 + 2 * nj].copy(), v[2 + 2 * nj:2 + 3 * nj]
        pos[:7] += rng.normal(0.0, JS_Q_STD)
        vel[:7] += rng.normal(0.0, JS_DQ_STD)
        js = JointState(name=list(names))
        js.header.stamp = rclpy.time.Time(seconds=int(t), nanoseconds=int(round((t - int(t)) * 1e9))).to_msg()
        js.position, js.velocity, js.effort = pos.tolist(), vel.tolist(), eff.tolist()
        for p_ in pubs:
            p_.publish(js)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def camera_process(jobs, done, cam_names_ok):
    """9/12 (lab Alienware, the user: "use more cores"): the cameras in their OWN process (own core, own Python interpreter: no
    GIL shared with the 1 kHz physics). Same model (build_model), same rendering and noise as World.publish_cameras; the state
    comes from the physics loop at each camera frame (positions, mocap bodies, time, the person's arm length, the held object)."""
    rclpy.init()
    model = build_model()
    data = mujoco.MjData(model)
    node = rclpy.create_node('mujoco_cameras')
    shim = type('CamShim', (), {})()
    shim.m, shim.d, shim.rng = model, data, np.random.default_rng(1)
    shim.noise = {name: scene.DepthNoise(name, shim.rng) for name in scene.CAMERAS}
    shim.cam_pubs = {name: {k: node.create_publisher(typ, c['ns'] + topic, 5) for k, typ, topic in (
        ('rgb', Image, '/color/image_raw'), ('depth', Image, '/aligned_depth_to_color/image_raw'),
        ('info', CameraInfo, '/color/camera_info'), ('dinfo', CameraInfo, '/aligned_depth_to_color/camera_info'))}
        for name, c in scene.CAMERAS.items()}
    shim.mask_pub = node.create_publisher(Image, '/d405/d405/object_mask', 5)
    shim.hands_pub = node.create_publisher(Image, '/d405/d405/hands_mask', 5) if HANDS_MASK else None
    body = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n)
    shim.obj_geoms = {n: np.flatnonzero(model.geom_bodyid == body(n)) for n in scene.OBJECTS}
    shim.attached, shim.last_object = '', ''
    shim.get_logger = node.get_logger
    arm_geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'upper_arm')
    renderers = make_renderers(model)
    cam_names_ok.set()
    while True:
        job = jobs.get()
        if job is None:
            break
        qpos, mpos, mquat, t, arm_len, names, held = job
        data.qpos[:], data.mocap_pos[:], data.mocap_quat[:], data.time = qpos, mpos, mquat, t
        if arm_geom >= 0 and arm_len is not None:
            model.geom_size[arm_geom][1] = arm_len
        mujoco.mj_kinematics(model, data)
        mujoco.mj_camlight(model, data)
        try:
            World.publish_cameras(shim, renderers, names, data, held)
        except Exception as error:  # noqa: BLE001
            node.get_logger().warn(f'camera process: {error}', throttle_duration_sec=5.0)
        done.release()
    for r in renderers.values():
        r.close()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


class VideoRec:
    """11/12/2026 (the user: "I want to see all the failed trials in sequence, so I label why"): GRASP_SIM_VIDEO=<file.mp4> records
    the run at GRASP_SIM_VIDEO_FPS frames per SIMULATED second (default 10): the D455 view (as the lab camera), the D405 view and a
    close-up of the hand-over, with the simulated time, the offer and the executor's phase written on it; <file>.csv gives each
    frame's simulated time, to cut the trials (trials.jsonl: sim_t0 / sim_t1). Read-only on the physics: in lockstep the run stays
    the same as without it."""

    def __init__(self, model, data, world, path):
        import cv2
        self.cv2, self.d, self.world = cv2, data, world
        self.fps = 10.0
        self.main = mujoco.Renderer(model, 480, 848)
        self.small = mujoco.Renderer(model, 240, 320)
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 0.75, 135.0, -30.0
        self.link7 = model.body('fr3_link7').id
        self.look = None
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        self.w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (960, 480))
        self.meta = open(path[:-4] + '.csv', 'w', encoding='utf-8')
        self.meta.write('frame,sim_t,offer,phase\n')
        self.next_t, self.n = 0.0, 0

    def tick(self):
        d = self.d
        if d.time < self.next_t:
            return
        self.next_t += 1.0 / self.fps
        cv2 = self.cv2
        tcp = d.xpos[self.link7].copy()
        hand = self.world.hand[0] if self.world.hand is not None else tcp
        tgt = 0.5 * (tcp + np.asarray(hand, float))
        self.look = tgt if self.look is None else self.look + 0.15 * (tgt - self.look)
        self.cam.lookat[:] = self.look
        self.main.update_scene(d, camera='main')
        a = cv2.resize(self.main.render(), (640, 362))[:360]
        self.small.update_scene(d, camera='d405')
        b = self.small.render().copy()
        self.small.update_scene(d, camera=self.cam)
        c = self.small.render().copy()
        img = np.zeros((480, 960, 3), np.uint8)
        img[:360, :640], img[:240, 640:], img[240:, 640:] = a, b, c
        ov = self.world.overlay
        for i, txt in enumerate((f'sim {d.time:7.2f} s', ov.get('offer', ''), ov.get('phase', ''))):
            cv2.putText(img, txt, (12, 395 + 30 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
        f_ = float(getattr(self.world, 'hand_force_now', 0.0) or 0.0)   # 11/12: the force on the hand, red over 20 N
        cv2.putText(img, f'forza sulla mano {f_:5.0f} N', (330, 395), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 60, 60) if f_ > 20 else (160, 160, 160), 2, cv2.LINE_AA)
        cv2.putText(img, 'D405', (648, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2, cv2.LINE_AA)
        self.w.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        self.meta.write(f'{self.n},{d.time:.3f},"{ov.get("offer", "")}",{ov.get("phase", "")}\n')
        self.n += 1
        if self.n % 50 == 0:
            self.meta.flush()

    def close(self):
        self.w.release()
        self.meta.close()


class VideoHD:
    """23/12/2026 (videos for the thesis): GRASP_SIM_VIDEO_HD=<file without extension> records at 30 frames per SIMULATED second separate clean
    videos (no text): one per free camera of GRASP_SIM_VIDEO_CAMS (name:distance:azimuth:elevation[:x:y:z], comma separated; without x:y:z it
    follows the gripper and the hand), 1280x720, and _d405 (the wrist camera); <file>.csv gives each frame's simulated time, offer and phase. Read-only on the physics, as VideoRec."""

    def __init__(self, model, data, world, path):
        import cv2
        self.cv2, self.d, self.world, self.fps = cv2, data, world, 30.0
        self.big, self.small = mujoco.Renderer(model, 720, 1280), mujoco.Renderer(model, 480, 640)
        self.link7, self.look = model.body('fr3_link7').id, None
        self.cams = {}
        self.fixed = set()
        for spec in os.environ.get('GRASP_SIM_VIDEO_CAMS', 'scena:2.0:90:-14:0.45:-0.05:0.35,presa:0.85:90:-22').split(','):
            name, *v = spec.split(':')
            v = [float(x) for x in v]
            dist, az, el = v[:3]
            c = mujoco.MjvCamera()
            if len(v) == 6:
                c.lookat[:] = v[3:]
                self.fixed.add(name)
            c.type, c.distance, c.azimuth, c.elevation = mujoco.mjtCamera.mjCAMERA_FREE, dist, az, el
            self.cams[name] = c
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        code = cv2.VideoWriter_fourcc(*'mp4v')
        self.w = {n: cv2.VideoWriter(f'{path}_{n}.mp4', code, self.fps, size) for n, size in [(n, (1280, 720)) for n in self.cams] + [('d405', (640, 480))]}
        self.meta = open(path + '.csv', 'w', encoding='utf-8')
        self.meta.write('frame,sim_t,offer,phase\n')
        self.next_t, self.n = 0.0, 0

    def tick(self):
        d = self.d
        if d.time < self.next_t:
            return
        self.next_t += 1.0 / self.fps
        wrist = d.xpos[self.link7].copy()
        hand = self.world.hand[0] if self.world.hand is not None else wrist
        tgt = 0.5 * (wrist + np.asarray(hand, float))
        self.look = tgt if self.look is None else self.look + 0.05 * (tgt - self.look)
        for name in self.cams:
            if name not in self.fixed:
                self.cams[name].lookat[:] = self.look
        for name, r, cam in [(n, self.big, c) for n, c in self.cams.items()] + [('d405', self.small, 'd405')]:
            r.update_scene(d, camera=cam)
            img = self.cv2.cvtColor(r.render(), self.cv2.COLOR_RGB2BGR)
            # the empty background is pure black: light grey in the video (large areas only, never a dark detail of the scene)
            k, lab, st, _ = self.cv2.connectedComponentsWithStats((img.max(2) == 0).astype(np.uint8), connectivity=4)
            for j in range(1, k):
                if st[j, self.cv2.CC_STAT_AREA] > 3000:
                    img[lab == j] = (236, 232, 228)
            self.w[name].write(img)
        ov = self.world.overlay
        self.meta.write(f'{self.n},{d.time:.3f},"{ov.get("offer", "")}",{ov.get("phase", "")}\n')
        self.n += 1
        if self.n % 50 == 0:
            self.meta.flush()

    def close(self):
        for w in self.w.values():
            w.release()
        self.meta.close()


def main():
    # 9/12: the GIL hand-over interval between the physics loop and the ROS executor thread (Python's default 5 ms let the
    # executor's callbacks hold the loop for whole milliseconds at 1 kHz); GRASP_SIM_SWITCH_S to change it
    sys.setswitchinterval(0.00002)
    rclpy.init()
    model = build_model()
    data = mujoco.MjData(model)
    world = World(model, data)
    executor = SingleThreadedExecutor()
    executor.add_node(world)
    def spin_world():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass  # The launch process shut down the ROS context.
        except _rclpy.RCLError as exc:
            # SIGINT can invalidate the context between the spin check and wait set creation.
            if rclpy.ok() or 'failed to initialize wait set: the given context is not valid' not in str(exc):
                raise

    spin_thread = threading.Thread(target=spin_world, daemon=True)
    spin_thread.start()
    world.declare_parameter('viewer', True)
    viewer = (mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
              if world.get_parameter('viewer').value and os.environ.get('DISPLAY') else None)
    if viewer is not None:
        viewer.cam.lookat[:], viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = (0.45, -0.1, 0.2), 1.6, \
            -140.0, -20.0
    make_renderers_ = lambda: make_renderers(model)

    # 9/12 (lab Alienware, the user: "use more cores"): GRASP_SIM_RENDER_THREAD=1 (default) renders and publishes the cameras in
    # their own thread (own EGL context) on a copy of the state taken at the frame's time, while the physics goes on: the frames
    # and their stamps are the same, the 5-7 s of rendering per 10 s of simulation leave the physics loop. The loop waits only
    # when the render thread is a whole frame behind (no frame is skipped: the camera rates stay exact in simulated time).
    # GRASP_SIM_RENDER = proc (default: the cameras in their own process) | thread | inline (as before 9/12)
    RENDER = os.environ.get('GRASP_SIM_RENDER', 'proc')
    RENDER_THREAD = RENDER == 'thread'
    RENDER_PROC = RENDER == 'proc'
    if os.environ.get('GRASP_SIM_STATE_PROC', '1') == '1':
        import multiprocessing as mp_s
        names_ = [*scene.JOINTS, *scene.FINGERS]
        assert len(names_) == 9
        sbuf = mp_s.get_context('spawn').RawArray('d', 2 + 3 * len(names_))
        sproc = mp_s.get_context('spawn').Process(target=state_process, args=(sbuf, names_), daemon=True)
        sproc.start()
        world.state_buf = np.frombuffer(sbuf, dtype=np.float64)
        world.get_logger().info('joint states in their own process (GRASP_SIM_STATE_PROC=1)')
    if RENDER_PROC:
        import multiprocessing as mp
        ctx = mp.get_context('spawn')
        jobs, done, ok_ = ctx.Queue(maxsize=2), ctx.Semaphore(2), ctx.Event()
        cproc = ctx.Process(target=camera_process, args=(jobs, done, ok_), daemon=True)
        cproc.start()
        ok_.wait(120)
        renderers = {}
        world.get_logger().info('cameras in their own process (GRASP_SIM_RENDER=proc)')
    elif RENDER_THREAD:
        import queue
        jobs, pool = queue.Queue(maxsize=2), queue.Queue()
        for _ in range(3):
            pool.put(mujoco.MjData(model))
        ready = threading.Event()
        holder = {}

        def render_loop():
            rr = make_renderers_()
            holder['r'] = rr
            ready.set()
            while True:
                job = jobs.get()
                if job is None:
                    break
                snap, names_, held_ = job
                try:
                    mujoco.mj_kinematics(model, snap)
                    mujoco.mj_camlight(model, snap)
                    world.publish_cameras(rr, names_, snap, held_)
                except Exception as error:  # noqa: BLE001
                    world.get_logger().warn(f'render thread: {error}', throttle_duration_sec=5.0)
                pool.put(snap)
            for r_ in rr.values():
                r_.close()

        rthread = threading.Thread(target=render_loop, daemon=True)
        rthread.start()
        ready.wait()
        renderers = {}
    else:
        renderers = make_renderers_()
    world.get_logger().info('MuJoCo world ready (FR3, D455, D405, ' + ', '.join(scene.OBJECTS) + ')')
    VREC = VideoRec(model, data, world, os.environ['GRASP_SIM_VIDEO']) if os.environ.get('GRASP_SIM_VIDEO') else None   # 11/12
    if os.environ.get('GRASP_SIM_VIDEO_HD'):
        VREC = VideoHD(model, data, world, os.environ['GRASP_SIM_VIDEO_HD'])

    wall0, step, next_camera = time.perf_counter(), 0, 0.0
    next_cam = {n: 0.0 for n in scene.CAMERAS}
    LS = None
    if os.environ.get('GRASP_SIM_LOCKSTEP', '0') == '1':
        # 10/12/2026 (the user: "the same run must give the same result on the lab PC and on the laptop"): lockstep_site/lockstep.py
        import lockstep
        import subprocess
        from ament_index_python.packages import get_package_share_directory
        xacro = os.path.join(get_package_share_directory('franka_description'), 'robots', 'fr3', 'fr3.urdf.xacro')
        from urdf_tf import RobotTF
        world.robot_tf = RobotTF(subprocess.run(['xacro', xacro, 'hand:=true', 'ee_id:=franka_hand'], check=True,
                                                capture_output=True, text=True).stdout)
        assert RENDER_PROC is False and RENDER_THREAD is False and getattr(world, 'state_buf', None) is None, \
            'lockstep: GRASP_SIM_RENDER=inline and GRASP_SIM_STATE_PROC=0 (the launch sets them)'
        LS = lockstep.Master(world, lambda t_ns: world.clock_pub.publish(Clock(clock=rclpy.time.Time(nanoseconds=int(t_ns)).to_msg())))
        LS.startup()
        wall0 = time.perf_counter()
        world.get_logger().info('lockstep: the physics starts')
    try:
        PROF = os.environ.get('GRASP_SIM_PROFILE', '0') == '1'   # 9/12: wall time per part of the loop (real-time factor < 1)
        prof = dict.fromkeys(('control', 'step', 'clock', 'state', 'cameras', 'tf', 'sleep'), 0.0)
        pc = time.perf_counter
        while rclpy.ok() and (viewer is None or viewer.is_running()):
            t0 = pc()
            if LS is not None and lockstep.PIPE and getattr(LS, '_prev', None):   # 11/12 pipelined: the nodes' messages up to tick T-1
                LS.apply(LS._prev[0])
            world.control()
            t1 = pc()
            mujoco.mj_step(model, data)
            step += 1
            if getattr(world, 'grip_dbg_t', None):
                world.grip_dbg_tick()
            if VREC is not None:
                VREC.tick()
            # 11/12 (the user: "the twin is too slow"): GRASP_SIM_TICK_MS=5: physics and torque control at 1 kHz as always, the clock, the
            # joint states and the lockstep's turn of the nodes every 5 ms (the planner at 200 Hz: FOLLOWER_ARGS rate)
            if TICK_N > 1 and step % TICK_N:
                continue
            t2 = pc()
            if LS is None:
                world.clock_pub.publish(Clock(clock=world.stamp()))
            t3 = pc()
            if step % JOINT_STATE_EVERY == 0:
                world.publish_state()
            t4 = pc()
            due = [n for n in scene.CAMERAS if data.time >= next_cam[n]]   # 1/12: each camera at its own rate (D455 60, D405 30 Hz)
            if due:
                for n in due:
                    next_cam[n] += 1.0 / scene.CAMERAS[n].get('hz', 1.0 / CAMERA_DT)
                if RENDER_PROC:
                    done.acquire()   # at most 2 frames in flight: no frame is skipped, the rates stay exact in simulated time
                    arm_len = float(model.geom_size[world.arm_geom][1]) if world.arm_geom >= 0 else None
                    jobs.put((data.qpos.copy(), data.mocap_pos.copy(), data.mocap_quat.copy(), data.time, arm_len, due,
                              world.attached or world.last_object or ''))
                elif RENDER_THREAD:
                    snap = pool.get()   # the state that the cameras see: positions, mocap bodies, time (kinematics in the thread)
                    snap.qpos[:], snap.mocap_pos[:], snap.mocap_quat[:], snap.time = data.qpos, data.mocap_pos, data.mocap_quat, data.time
                    jobs.put((snap, due, world.attached or world.last_object or ''))
                else:
                    world.publish_cameras(renderers, due)
            t5 = pc()
            if WRENCH_DT < CAMERA_DT and data.time >= getattr(world, 'next_wrench', 0.0):
                world.next_wrench = data.time + WRENCH_DT
                world.publish_wrench()
            if data.time >= next_camera:
                next_camera += CAMERA_DT
                world.publish_tf()
                if WRENCH_DT >= CAMERA_DT:
                    world.publish_wrench()
                world.log_contacts()
                if viewer is not None:
                    try:
                        ov = world.overlay
                        viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                          f"{time.strftime('%H:%M:%S')}   sim {data.time:7.2f} s",
                                          f"{ov['offer']}   {ov['phase']}"))
                    except Exception:  # noqa: BLE001  a viewer without overlays
                        pass
                    viewer.sync()
            if LS is not None:   # the step's data out: delivered, then clock T, then every process done with T
                st_ = world.stamp()
                T_ = int(st_.sec) * 1_000_000_000 + int(st_.nanosec)
                (LS.step_pipe if lockstep.PIPE else LS.step)(T_, lambda st_=st_: world.clock_pub.publish(Clock(clock=st_)))
                if step % int(round(10.0 / DT)) == 0:
                    world.get_logger().info(f'lockstep: waiting {LS.wait_s:.1f} s of the last 10 s sim; ' + LS.report())
                    LS.wait_s = 0.0
            if PROF:
                t6 = pc()
                for k, a, b in (('control', t0, t1), ('step', t1, t2), ('clock', t2, t3), ('state', t3, t4), ('cameras', t4, t5), ('tf', t5, t6)):
                    prof[k] += b - a
                if step % int(round(10.0 / DT)) == 0:
                    tot = sum(prof.values())
                    world.get_logger().info('loop wall per 10 s sim: ' + ', '.join(f'{k} {v:.2f} s' for k, v in prof.items()) + f' (total {tot:.2f})'
                                            + ' | control: ' + ', '.join(f'{k} {v:.2f}' for k, v in (PROF_C or {}).items()))
                    if PROF_C is not None:
                        PROF_C.clear()
                    prof = dict.fromkeys(prof, 0.0)
            if step % int(round(10.0 / DT)) == 0:  # every 10 s of simulation
                world.get_logger().info(f'real-time factor {data.time / (time.perf_counter() - wall0):.2f}')
            ahead = data.time - (time.perf_counter() - wall0)
            if ahead > 0.001:
                ts_ = pc()
                time.sleep(ahead)
                if PROF:
                    prof['sleep'] += pc() - ts_
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if RENDER_THREAD or RENDER_PROC:
            jobs.put(None)
        for r in renderers.values():
            r.close()
        if VREC is not None:
            VREC.close()
        if viewer is not None:
            viewer.close()
        executor.shutdown()
        spin_thread.join()
        world.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
