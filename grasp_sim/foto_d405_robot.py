#!/usr/bin/env python3
"""9/12/2026 (the user: "where the D405 sits on the FR3: a picture of the whole robot"): the twin's FR3 (scene.py extrinsics of the
D405 on fr3_link8) at the start posture and at the view pose, the whole robot framed, the D405 marked (yellow box) with its
optical axis (green arrow, 30 cm)."""
import os, sys
os.environ.setdefault('MUJOCO_GL', 'egl')
import numpy as np, mujoco
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene, mujoco_world as MW
from PIL import Image, ImageDraw
out = sys.argv[1]
m = MW.build_model()
d = mujoco.MjData(m)
arm = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f'fr3_joint{i}') for i in range(1, 8)]
d405 = [i for i in range(m.ncam) if 'd405' in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_CAMERA, i) or '')][0]
poses = {'A_posa_iniziale': scene.Q_HOME, 'B_posa_inclinata_verso_la_mano': (0.0, -0.2, 0.0, -2.2, 0.0, 2.0, 0.785)}
views = [('lato', 1.9, 90, -15, None), ('tre_quarti', 1.9, 135, -20, None), ('dietro_alto', 1.9, 200, -35, None),
         ('mano_da_vicino', 0.35, 135, -15, 'hand'), ('mano_da_vicino_fronte', 0.35, 45, -10, 'hand')]
for tag, q in poses.items():
    for j, v in zip(arm, q):
        d.qpos[m.jnt_qposadr[j]] = v
    mujoco.mj_forward(m, d)
    cp, cR = d.cam_xpos[d405].copy(), d.cam_xmat[d405].reshape(3, 3).copy()
    look = -cR[:, 2]
    r = mujoco.Renderer(m, 720, 960)
    for vn, dist, az, elv, tgt in views:
        LOOK = [0.25, 0.0, 0.45] if tgt is None else (cp + 0.04 * look).tolist()
        cam = mujoco.MjvCamera()
        cam.lookat[:] = LOOK
        cam.distance, cam.azimuth, cam.elevation = dist, az, elv
        r.update_scene(d, cam)
        sc = r.scene
        def add(type_, size, pos, mat, rgba):
            if sc.ngeom >= sc.maxgeom: return
            g = sc.geoms[sc.ngeom]
            mujoco.mjv_initGeom(g, type_, np.asarray(size, float), np.asarray(pos, float), np.asarray(mat, float).ravel(), np.asarray(rgba, np.float32))
            sc.ngeom += 1
        g = sc.geoms[sc.ngeom] if sc.ngeom < sc.maxgeom else None
        if g is not None:
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.eye(3).ravel(), np.array([0, 0.9, 0, 1], np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, 0.01, cp, cp + 0.30 * look)
            sc.ngeom += 1
        img = Image.fromarray(r.render())
        dr = ImageDraw.Draw(img)
        el = np.degrees(np.arcsin(-look[2]))
        dr.text((20, 20), f'FR3 {tag.replace("_", " ")} - vista {vn}', fill=(255, 255, 255))
        dr.text((20, 40), f'D405 + supporto Franka (nero) sulla faccia frontale della mano; verde = asse ottico, {el:.0f} gradi sotto l orizzontale', fill=(255, 255, 0))
        img.save(os.path.join(out, f'{tag}_{vn}.png'))
    print(tag, 'D405 at', np.round(cp, 3).tolist(), 'looking', np.round(look, 2).tolist())
