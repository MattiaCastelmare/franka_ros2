#!/usr/bin/env python3
"""10/12/2026: physics-only: an object dropped upright from h over the twin's table: does it go through? python3 test_caduta.py [obj] [h]"""
import os, sys
sys.path.insert(0, '/ros2_ws/src/grasp_sim')
import numpy as np, mujoco
import scene, mujoco_world as MW
name = sys.argv[1] if len(sys.argv) > 1 else 'hammer'
h = float(sys.argv[2]) if len(sys.argv) > 2 else 0.30
m = MW.build_model(); m = m[0] if isinstance(m, tuple) else m
d = mujoco.MjData(m)
oj = m.joint(name).id; a = m.jnt_qposadr[oj]; b = m.jnt_bodyid[oj]
gid = [g for g in range(m.ngeom) if m.geom_bodyid[g] == b]
print('geoms', [(int(m.geom_contype[g]), int(m.geom_conaffinity[g])) for g in gid], 'gravcomp', m.body_gravcomp[b])
tab = [g for g in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or '').startswith('table') or m.geom_bodyid[g] == 0 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
print('table-like geoms', [(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g), int(m.geom_contype[g]), int(m.geom_conaffinity[g]), np.round(m.geom_pos[g], 3).tolist(), np.round(m.geom_size[g], 3).tolist()) for g in tab][:4])
d.qpos[a:a + 3] = [0.45, -0.25, h]; d.qpos[a + 3:a + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
for k in range(2000):
    mujoco.mj_step(m, d)
    if k % 250 == 0:
        zmin = min(d.geom_xpos[g][2] - (np.abs(d.geom_xmat[g].reshape(3, 3)) @ m.geom_size[g])[2] for g in gid)
        print(f'{k} ms: centre z {d.qpos[a + 2]:.3f}, lowest point {zmin:.3f} (table top 0)')
