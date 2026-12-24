#!/usr/bin/env python3
"""23/12/2026 (the user: "the cards are detached from the fingers, they seem to float"; "the offers are an important part of the framework"): every offer
put in the person's hand without the robot, and measured on the VISIBLE skin: how many fingers touch the object, the palm's distance, how deep the
skin goes into it, where along the hand the object rests; with a close-up picture.
  controllo_offerte.py OUT_DIR JOBS.json [K/N]      JOBS: [[object, mode, side], ...]; mode lab_* = the lab offers (GRASP_SIM_LAB_OFFERS)"""
import json, os, sys
os.environ.setdefault('GRASP_SIM_OFFERS', '4')
HERE = os.path.dirname(os.path.abspath(__file__))
G = os.path.join(HERE, '..', '..', '..', 'grasp_sim')
sys.path[:0] = [G, os.path.join(G, 'human')]
import cv2, mujoco, numpy as np, rclpy
os.chdir(G)
import mujoco_world as W, scene
OUT, JOBS = sys.argv[1], json.load(open(sys.argv[2]))
k_, n_ = map(int, sys.argv[3].split('/')) if len(sys.argv) > 3 else (0, 1)
os.makedirs(OUT, exist_ok=True)
rclpy.init()
FING = ('thumb', 'index', 'middle', 'ring', 'little')
m = W.build_model()
m.vis.headlight.ambient[:] = 0.40                                       # pictures only
m.vis.map.znear = 0.02 / m.stat.extent                                  # nothing cut away in front of the camera
ren = mujoco.Renderer(m, 480, 640)


def offer(name, mode, side, i):
    if mode.startswith('lab_'):
        o = next(x for x in scene.LAB_OFFERS[name] if x['mode'] == mode)
        if scene.NATURAL:
            o = scene.natural_lab(name, o, np.random.default_rng([i, 11]))
        return {k: v for k, v in o.items() if k not in ('give', 'Rh', 'label')}, np.asarray(o['give'], float), np.asarray(o['Rh'], float)
    rng = np.random.default_rng([i, 11])
    for _ in range(2 if scene.NATURAL else 12):
        off = scene.offer_set(name, mode, side, rng)
        op = scene.offer_pose_person(mode, side, rng, name) if off else None
        if op:
            return dict(off, stand=op['stand'], facing=op['facing']), np.asarray(op['palm'], float), np.asarray(op['R'], float)
    return None


rows = []
for i, (name, mode, side) in list(enumerate(JOBS))[k_::n_]:
    got = offer(name, mode, side, i)
    if got is None:
        rows.append(dict(obj=name, mode=mode, side=side, bad='no pose')); continue
    off, give, R = got
    d = mujoco.MjData(m)
    w = W.World(m, d)
    w.on_offer(type('M', (), {'data': json.dumps(dict(off, object=name), default=lambda a: np.asarray(a).tolist())})())
    w.hand = None; w.control(); mujoco.mj_step(m, d); w.tb_torso, w.hand_R_used = None, None
    w.held, w.park_request = name, True
    for _ in range(int(3.0 / W.DT)):
        w.hand = (give, R); w.control(); mujoco.mj_step(m, d)
    scn = mujoco.MjvScene(m, maxgeom=20000)
    cam, opt = mujoco.MjvCamera(), mujoco.MjvOption()
    mujoco.mjv_updateScene(m, d, opt, None, cam, mujoco.mjtCatBit.mjCAT_ALL, scn)
    mujoco.mjv_updateSkin(m, d, scn)
    S = np.array(scn.skinvert).reshape(-1, 3)
    b = m.body(name).id
    po, Ro = d.xpos[b].copy(), d.xmat[b].reshape(3, 3).copy()
    pp, Rh = (np.asarray(x, float) for x in w.tb.palm_pose)
    H = (S - pp) @ Rh
    near = np.linalg.norm(S - pp, axis=1) < 0.20
    H, Q = H[near], ((S - po) @ Ro)[near]
    D = np.array([scene.object_distance(name, q) for q in Q]) * 1000      # mm, negative = the skin inside the object
    C = {f: (np.asarray(p, float) - pp) @ Rh for f, p in w.tb.chain_pts.items()}
    def to_chain(P, c):
        best = np.full(len(P), 9.0)
        for a, e in zip(c[:-1], c[1:]):
            t = np.clip(((P - a) @ (e - a)) / max((e - a) @ (e - a), 1e-9), 0, 1)
            best = np.minimum(best, np.linalg.norm(P - a - t[:, None] * (e - a), axis=1))
        return best
    dist = np.stack([to_chain(H, C[f][1:] if f == 'thumb' else C[f]) for f in FING])
    own = np.where(dist.min(0) < 0.016, dist.argmin(0), 5)
    own[(own == 5) & (np.abs(H[:, 0] + 0.03) > 0.09)] = 6                   # 5 = the palm, 6 = the forearm
    gap = {n: (round(float(D[own == j].min()), 1) if (own == j).any() else None) for j, n in enumerate(FING + ('palm',))}
    t = Rh.T @ (po - pp)
    P = (scene.object_points(name, 400) @ Ro.T + po - pp) @ Rh
    if os.environ.get('DBG'):
        print('DBG', name, 'gravcomp', m.body_gravcomp[b], 'mask', getattr(w, '_held_mask', None), 'vel', np.round(d.cvel[b], 3), [(m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name, round(1000 * c.dist, 1)) for c in d.contact if b in (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2])], 'hand off', np.round(1000 * (d.xpos[w.handbody[w.welded[0]]] - pp), 1), flush=True)
    rows.append(dict(obj=name, mode=mode, side=side, gap=gap, centre_cm=(100 * t).round(1).tolist(), x_cm=[round(100 * float(v), 1) for v in (P[:, 0].min(), P[:, 0].max())],
                     touch=[f for f, g in gap.items() if g is not None and g < 4.0], deep=round(-min(g for g in gap.values() if g is not None), 1),
                     turned_deg=round(float(np.degrees(np.arccos(np.clip((np.trace((Rh.T @ Ro).T @ np.asarray(scene.OFFER[name]['R'])) - 1) / 2, -1, 1)))), 1),
                     chain_mm=round(1000 * max(float(np.abs(np.asarray(scene.OFFER[name]['chain'][f]) - C[f]).max()) for f in FING), 1) if 'chain' in scene.OFFER[name] else None,
                     moved_mm=round(1000 * float(np.linalg.norm(t - np.asarray(scene.OFFER[name]['t']))), 1),
                     tilt=round(float(np.degrees(np.arccos(np.clip(Rh[2, 2], -1, 1)))), 0)))
    im = []
    f = np.degrees(np.arctan2(-Rh[1, 0], -Rh[0, 0]))                       # looking back along the fingers: from the robot, from the thumb's side, from above
    for az, el in ((f + 25, -20), (f + (90 if side == 'r' else -90), -12), (f + 180, -80)):
        cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = 0.5 * po + 0.5 * pp, 0.46, az, el
        ren.update_scene(d, cam); im.append(cv2.cvtColor(ren.render(), cv2.COLOR_RGB2BGR)[:, 60:580])
    im = np.hstack(im)
    r = rows[-1]
    cv2.putText(im, f"{name} {mode} {side}", (10, 30), 0, .9, (0, 90, 255), 2); cv2.putText(im, 'touch: ' + ' '.join(r['touch']), (10, 60), 0, .7, (0, 160, 0), 2)
    cv2.imwrite(f'{OUT}/{i:03d}_{name}_{mode}_{side}.jpg', im)
    w.destroy_node()
    print(i, json.dumps(r), flush=True)
json.dump(rows, open(f'{OUT}/r_{k_}.json', 'w'))
