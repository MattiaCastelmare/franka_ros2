#!/usr/bin/env python3
"""9/12/2026 (the user: a picture of where the D405 sits on the FR3): the twin's MuJoCo model (scene.py extrinsics), the FR3 at
the start posture (first joint state of the FR3 bag) and at a vertical pre-grasp; an outside view and the D405's own image."""
import os, sys
os.environ.setdefault('MUJOCO_GL', 'egl')
import numpy as np, mujoco
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene, mujoco_world as MW
from PIL import Image
out = sys.argv[1]
m = MW.build_model()
d = mujoco.MjData(m)
arm = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f'fr3_joint{i}') for i in range(1, 8)]
poses = {'1_posa_iniziale': scene.Q_HOME, '2_pre_presa_verticale': (0.0, 0.25, 0.0, -2.0, 0.0, 2.25, 0.785)}
cams = list(range(m.ncam))
names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_CAMERA, i) for i in range(m.ncam)]
print('cameras', names)
d405 = [i for i, n in zip(cams, names) if n and 'd405' in n][0]
for tag, q in poses.items():
    for j, v in zip(arm, q):
        d.qpos[m.jnt_qposadr[j]] = v
    mujoco.mj_forward(m, d)
    cp, cR = d.cam_xpos[d405].copy(), d.cam_xmat[d405].reshape(3, 3).copy()
    look = -cR[:, 2]
    el = np.degrees(np.arcsin(-look[2]))
    r = mujoco.Renderer(m, 720, 960)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = cp - 0.15 * np.array([0, 0, 1]) + 0.1 * look
    cam.distance, cam.azimuth, cam.elevation = 1.3, 150, -20
    r.update_scene(d, cam)
    Image.fromarray(r.render()).save(os.path.join(out, f'{tag}_vista_esterna.png'))
    cam.distance, cam.azimuth, cam.elevation = 1.1, 60, -10
    r.update_scene(d, cam)
    Image.fromarray(r.render()).save(os.path.join(out, f'{tag}_vista_esterna_2.png'))
    r2 = mujoco.Renderer(m, 480, 640)
    r2.update_scene(d, d405)
    Image.fromarray(r2.render()).save(os.path.join(out, f'{tag}_immagine_D405.png'))
    print(f'{tag}: D405 at {np.round(cp, 3).tolist()}, looking {np.round(look, 2).tolist()}, {el:.0f} deg below the horizontal')
