#!/usr/bin/env python3
"""10/12/2026: physics-only test of the twin (mujoco_world.build_model): the cup's wall exactly between the Franka Hand's fingers at the
TCP, the fingers closed by the twin's own controller (2000 N/m, 40 N clip): where do they stop? 0 mm = through the wall.
  python3 test_dita_tazza.py [object] [radial offset m]"""
import os, sys
sys.path.insert(0, '/ros2_ws/src/grasp_sim')
import numpy as np, mujoco
import scene, mujoco_world as MW
name = sys.argv[1] if len(sys.argv) > 1 else 'cup'
off = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
FREE = os.environ.get('FREE', '0') == '1'   # the object free (weightless), not held still
m = MW.build_model()
m = m[0] if isinstance(m, tuple) else m
d = mujoco.MjData(m)
q0 = [0.0, -0.3, 0.0, -2.2, 0.0, 1.9, 0.785]
for i in range(7):
    d.qpos[m.jnt_qposadr[m.joint(f'fr3_joint{i + 1}').id]] = q0[i]
fq = [m.jnt_qposadr[m.joint(j).id] for j in scene.FINGERS]
fv = [m.jnt_dofadr[m.joint(j).id] for j in scene.FINGERS]
for a in fq: d.qpos[a] = scene.FINGER_OPEN_M
mujoco.mj_forward(m, d)
tcp = m.body('fr3_hand_tcp').id if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'fr3_hand_tcp') >= 0 else None
if tcp is not None:
    p, R = d.xpos[tcp].copy(), d.xmat[tcp].reshape(3, 3).copy()
else:
    s_ = m.site('hand_tcp_site').id; p, R = d.site_xpos[s_].copy(), d.site_xmat[s_].reshape(3, 3).copy()
y = R[:, 1]; y[2] = 0; y /= np.linalg.norm(y)          # closing axis, horizontal
x = np.cross(y, [0, 0, 1.0])
Rc = np.column_stack([y, x, [0, 0, 1.0]])               # cup frame: its +x (wall at r=0.05) along the closing axis
oj = m.joint(name).id; a = m.jnt_qposadr[oj]; v = m.jnt_dofadr[oj]
wall = np.array([0.05 + off, 0.0, 0.015]) if name == 'cup' else np.zeros(3)
pos = p - Rc @ wall
d.qpos[a:a + 3] = pos; d.qpos[a + 3:a + 7] = scene.matrix_quat(Rc)
# arm and object held still (the arm by holding qpos, the object weightless + its pose held each step in xy/z: only the fingers act)
mujoco.mj_forward(m, d)
arm = [m.jnt_qposadr[m.joint(f'fr3_joint{i + 1}').id] for i in range(7)]
armv = [m.jnt_dofadr[m.joint(f'fr3_joint{i + 1}').id] for i in range(7)]
qa = d.qpos[arm].copy(); po = d.qpos[a:a + 7].copy()
geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.joint(name).id and True]
gid = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.jnt_bodyid[oj]]
print('object geoms', len(gid), 'contype/conaff', set((int(m.geom_contype[g]), int(m.geom_conaffinity[g])) for g in gid))
fg = [g for g in range(m.ngeom) if 'finger' in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or '') or m.body(m.geom_bodyid[g]).name in ('fr3_leftfinger', 'fr3_rightfinger')]
print('finger geoms', [(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g), int(m.geom_type[g]), int(m.geom_contype[g]), int(m.geom_conaffinity[g])) for g in fg])
ref = scene.FINGER_OPEN_M
out = []
m.body_gravcomp[m.jnt_bodyid[oj]] = 1.0 if FREE else 0.0
for k in range(1500):
    ref = max(0.0, ref - scene.GRIPPER_SPEED_M_S * m.opt.timestep)
    d.qfrc_applied[:] = 0
    for qa_, va_ in zip(fq, fv):
        f = 2000.0 * (ref - d.qpos[qa_]) - 40.0 * d.qvel[va_]
        d.qfrc_applied[va_] = np.clip(f, -scene.GRASP_FORCE_N, scene.GRASP_FORCE_N)
    d.qpos[arm] = qa; d.qvel[armv] = 0
    if not FREE:
        d.qpos[a:a + 7] = po; d.qvel[v:v + 6] = 0
    mujoco.mj_step(m, d)
    if k % 100 == 0:
        cs = [(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, c.geom1), mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, c.geom2), round(c.dist * 1000, 1)) for c in d.contact[:d.ncon]
              if (c.geom1 in gid or c.geom2 in gid)]
        out.append(f'{k} ms: width {1000 * sum(d.qpos[fq]):.1f} mm, cup moved {1000 * np.linalg.norm(d.qpos[a:a + 3] - po[:3]):.0f} mm, object contacts {cs[:4]}')
print('\n'.join(out))
