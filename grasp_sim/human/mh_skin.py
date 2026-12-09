#!/usr/bin/env python3
"""26/11/2026 (the user: "a real skin: let us try"): the MakeHuman base mesh (CC0, skin/base.obj, its default skeleton and weights) as a
MuJoCo <skin> bound to the twin person's bone bodies (twin_body.py), so the person is one continuous surface instead of capsules.

Build (once):  python3 mh_skin.py   ->  skin/mh_skin.npz
  - the 'body' group of base.obj (13 380 vertices, quads -> triangles), MakeHuman's axes (y up, +x the body's left, +z forward,
    decimetres) to the twin's person frame (x right, y forward, z up, metres), scaled to the user (shoulders 1.45 m over the floor, as
    the motion library of the bags), the floor at z 0;
  - each of MakeHuman's 163 bones mapped to one twin body (BODY_OF: torso, neck, head, arms, legs, feet, the right hand's palm and 15
    phalanges, the left hand as one body), its weights summed per body and normalised per vertex;
  - the bind pose of every twin body computed from MakeHuman's joints WITH THE SAME CONVENTIONS twin_body.py uses at run time (the bone's
    axis along z, its x from a reference: the torso's right for the limbs, the hand's y for the fingers), so the skin is undeformed in the
    rest pose and follows the bodies;
  - every triangle given to a garment by the twin body that weighs most on its vertices (sweater: torso above the belt, arms; trousers:
    pelvis, thighs, shins; shoes: feet; skin: neck, head, hands; hair: the head's top and back), one MuJoCo skin per garment.
Use: twin_body.skin_xml() (the <deformable> section) when skin/mh_skin.npz exists and SIM_SKIN is not 0."""
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SK = os.path.join(HERE, 'skin')
FINGER = {1: 'thumb', 2: 'index', 3: 'middle', 4: 'ring', 5: 'little'}


def body_of(bone):
    """The twin body (mocap body name without 'pb_', or 'hand' = the palm) a MakeHuman bone moves."""
    side = 'l' if bone.endswith('.L') else 'r' if bone.endswith('.R') else None
    b = bone.split('.')[0]
    if b.startswith(('upperarm',)):
        return f'upper_arm_{side}'
    if b.startswith('lowerarm'):
        return f'forearm_{side}'
    if b.startswith('upperleg'):
        return f'thigh_{side}'
    if b.startswith('lowerleg'):
        return f'shin_{side}'
    if b.startswith(('foot', 'toe')):
        return f'foot_{side}'
    if b.startswith(('wrist', 'metacarpal', 'finger')):   # each hand its own palm (h<side>) and phalanges (f<side>_<finger>_<k>)
        if b.startswith('finger'):
            n, k = b[6:].split('-')
            return f'f{side}_{FINGER[int(n)]}_{int(k) - 1}'
        return f'h{side}'
    if b.startswith('neck'):
        return 'neck'
    if b.startswith(('head', 'jaw', 'eye', 'levator', 'oculi', 'orbicularis', 'oris', 'risorius', 'special', 'temporalis', 'tongue')):
        return 'head'
    if b.startswith(('spine03', 'spine02', 'spine01', 'breast', 'clavicle', 'shoulder01')):
        return 'chest'   # 26/11: the chest follows the recorded shoulders and neck (one rigid torso stretched the skin into dents)
    return 'body'   # root, pelvis, the lower spine


def frame(z, ref):
    """The convention of twin_body.bone_frame: z along the bone, x the reference made perpendicular to it, y = z x x."""
    z = np.asarray(z, float) / max(np.linalg.norm(z), 1e-12)
    x = np.asarray(ref, float) - (np.asarray(ref, float) @ z) * z
    if np.linalg.norm(x) < 1e-6:
        x = np.cross([0.0, 1.0, 0.0], z)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def chest_frame(sh_l, sh_r, up_v):
    """26/11: the chest bone (twin_body and the bind alike): x from the left to the right shoulder, z the torso's up made perpendicular."""
    x = np.asarray(sh_r, float) - np.asarray(sh_l, float)
    x /= max(np.linalg.norm(x), 1e-9)
    z = np.asarray(up_v, float) - (np.asarray(up_v, float) @ x) * x
    z /= max(np.linalg.norm(z), 1e-9)
    return np.column_stack([x, np.cross(z, x), z])


def quat(R):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(R).as_quat()[[3, 0, 1, 2]]


def build():
    V, faces, cur = [], [], None
    for line in open(os.path.join(SK, 'base.obj')):
        if line.startswith('v '):
            V.append([float(x) for x in line.split()[1:4]])
        elif line.startswith('g '):
            cur = line.split()[1]
        elif line.startswith('f ') and cur == 'body':
            faces.append([int(t.split('/')[0]) - 1 for t in line.split()[1:]])
    V = np.array(V)
    sk = json.load(open(os.path.join(SK, 'default.mhskel')))
    W = json.load(open(os.path.join(SK, 'default_weights.mhw')))['weights']
    # 26/11 (the user: "it is a woman, I am a man"): the base mesh is MakeHuman's neutral (half male, half female); its macro target
    # caucasian-male-young (CC0, data/targets/macrodetails) applied in full gives the young adult man, before the joints are read
    for line in open(os.path.join(SK, 'caucasian-male-young.target')):
        if line.strip() and not line.startswith('#'):
            i, dx, dy, dz = line.split()
            V[int(i)] += (float(dx), float(dy), float(dz))
    # 26/11 (the user: "it still has a woman's breasts"): the chest flattened: the vertices the breast bones move, pulled back by half
    # their bulge in front of the sternum's plane (MakeHuman's z is forward)
    bw = np.zeros(len(V))
    for bone, lst in W.items():
        if bone.startswith('breast'):
            for vi, w in lst:
                bw[vi] += float(w)
    if (bw > 0.05).any():   # the sternum's front: the midline vertices in the breasts' height band
        yb = V[bw > 0.05, 1]
        mid = (np.abs(V[:, 0]) < 0.25) & (V[:, 1] > yb.min()) & (V[:, 1] < yb.max()) & (V[:, 2] > 0)
        zst = np.percentile(V[mid, 2], 70) if mid.any() else V[bw > 0.05, 2].min()
        # (the user: "flat on the chest"): the whole bulge in front of the sternum removed where the breast bones weigh, a smooth
        # ramp of the weight (no edge)
        V[:, 2] -= np.clip(1.6 * bw, 0.0, 1.0) * np.clip(V[:, 2] - zst, 0.0, None)
        # (the user: "you can see the dents, make it flat"): the pull left a step where the breast weight fades (a V under the chest).
        # The chest's front then smoothed: Laplacian smoothing of the forward coordinate only, over the breast region grown by 3 rings
        # of neighbours, its strength fading to 0 at the region's edge (no new step), 40 iterations
        nb = [[] for _ in range(len(V))]
        for f in faces:
            for i in range(len(f)):
                a_, b_ = f[i], f[(i + 1) % len(f)]
                nb[a_].append(b_)
                nb[b_].append(a_)
        reg = (bw > 0.02).astype(float)
        for _ in range(3):   # grow by one ring, the strength halved each ring
            grown = reg.copy()
            for i in np.nonzero(reg > 0)[0]:
                for j in nb[i]:
                    grown[j] = max(grown[j], 0.5 * reg[i])
            reg = grown
        reg = np.clip(reg, 0.0, 1.0) * (V[:, 2] > 0)   # the front only
        idx = np.nonzero(reg > 0)[0]
        for _ in range(40):
            z = V[:, 2].copy()
            for i in idx:
                if nb[i]:
                    V[i, 2] = z[i] + 0.5 * reg[i] * (np.mean(z[nb[i]]) - z[i])
    # 27/11 (the user: "remove the bulge of the genitals, the legs are enough"): the crotch's front flattened to the thighs' front plane:
    # the front of the midline band (|x| < 0.6 dm) from the crotch to 1.5 dm over it capped at the plane of the thighs' front (MakeHuman
    # z), the cap fading out sideways and upwards (no step), then the same Laplacian smoothing of the forward coordinate as the chest
    used = np.zeros(len(V), bool)
    used[np.unique(np.concatenate([np.asarray(f) for f in faces]))] = True
    yc = V[used & (np.abs(V[:, 0]) < 0.15), 1].min()                 # the top of the gap between the legs
    band = used & (V[:, 2] > 0.3)
    side_ = band & (np.abs(V[:, 0]) > 0.7) & (np.abs(V[:, 0]) < 1.1) & (V[:, 1] > yc + 0.3) & (V[:, 1] < yc + 1.4)
    zcap = float(np.percentile(V[side_, 2], 50))
    # (the user: "now almost a dent, I want it smooth, nothing visible"): a hard cap with linear fades left a V crease. Now the weight
    # fades with a cosine (|x| 0.2 -> 0.6 dm, and in height), the cut is a soft minimum (softplus, 0.08 dm), then a light smoothing of
    # the forward coordinate inside the same patch only (a patch grown further put a step on the hip)
    cos_f = lambda t: 0.5 - 0.5 * np.cos(np.pi * np.clip(t, 0.0, 1.0))
    wx = cos_f((0.6 - np.abs(V[:, 0])) / 0.4)
    wy = cos_f((V[:, 1] - (yc - 0.1)) / 0.4) * cos_f((yc + 1.9 - V[:, 1]) / 0.6)
    wc = wx * wy * band
    k_ = 0.08
    ex = V[:, 2] - zcap
    V[:, 2] -= wc * k_ * np.logaddexp(0.0, ex / k_)
    # (the user: "still a dent, a shadow you can see"): under the cut the groin was a valley between the thighs, 1-5 cm behind their
    # front from 3 to 8 cm over the legs' gap (the shadow). Trousers bridge it: the front there raised to the thighs' front plane
    # (a soft maximum), fading with a cosine sideways (|x| 0.4 -> 0.75 dm) and in height (from the gap's top over 0.5 dm, up to 1.3 dm)
    nb_ = [[] for _ in range(len(V))]
    for f in faces:
        for i in range(len(f)):
            nb_[f[i]].append(f[(i + 1) % len(f)])
            nb_[f[(i + 1) % len(f)]].append(f[i])
    idx = np.nonzero(wc > 0)[0]
    for _ in range(60):
        z = V[:, 2].copy()
        for i in idx:
            if nb_[i]:
                V[i, 2] = z[i] + 0.5 * wc[i] * (np.mean(z[nb_[i]]) - z[i])
    # (after the smoothing, which pulled a fill back into the valley; then a light one of its own)
    wf = cos_f((0.75 - np.abs(V[:, 0])) / 0.35) * cos_f((V[:, 1] - (yc - 0.05)) / 0.35) * cos_f((yc + 1.3 - V[:, 1]) / 0.3) * band
    zf = zcap - 0.03
    V[:, 2] += wf * k_ * np.logaddexp(0.0, (zf - V[:, 2]) / k_)
    idx = np.nonzero(wf > 0)[0]
    for _ in range(12):
        z = V[:, 2].copy()
        for i in idx:
            if nb_[i]:
                V[i, 2] = z[i] + 0.5 * wf[i] * (np.mean(z[nb_[i]]) - z[i])
    # (the user: "still visible, a shadow"): what remained was MakeHuman's groin crease, two diagonal lines from the hips to the crotch
    # that the light shades. Taubin's lambda|mu smoothing (Taubin, "A signal processing approach to fair surface design", SIGGRAPH
    # 1995) of all three coordinates removes such creases without shrinking the surface; over the pelvis' front (|x| < 1.4 dm, from
    # under the crotch to 2.2 dm over it), the weight fading with a cosine (no step at the edge)
    wt = cos_f((1.4 - np.abs(V[:, 0])) / 0.5) * cos_f((V[:, 1] - (yc - 0.4)) / 0.4) * cos_f((yc + 2.2 - V[:, 1]) / 0.5) \
        * cos_f(V[:, 2] / 0.4) * used
    idx = np.nonzero(wt > 0)[0]
    nbi = [np.asarray(nb_[i]) for i in idx]
    for it in range(60):
        lam = 0.5 if it % 2 == 0 else -0.53
        V0 = V.copy()
        for i, nn in zip(idx, nbi):
            if len(nn):
                V[i] = V0[i] + lam * wt[i] * (V0[nn].mean(0) - V0[i])
    if os.environ.get('MH_PROFILE'):   # debug: the front's profile across the crotch
        for dy in (-0.3, -0.1, 0.1, 0.3, 0.5, 0.8, 1.1, 1.4, 1.7):
            row = []
            for x0 in np.arange(-1.2, 1.21, 0.15):
                b_ = used & (np.abs(V[:, 0] - x0) < 0.075) & (np.abs(V[:, 1] - (yc + dy)) < 0.1) & (V[:, 2] > 0)
                row.append(f'{V[b_, 2].max():5.2f}' if b_.any() else '  -  ')
            print(f'y=yc{dy:+.1f}', ' '.join(row))
    J = {n: V[ids].mean(0) for n, ids in sk['joints'].items()}
    # MakeHuman (dm; y up, +x left, +z forward) -> person frame (m; x right, y forward, z up), the floor at 0, the user's size
    floor_mh = V[np.unique(np.array(faces).ravel()), 1].min()
    conv = lambda p: np.array([-p[..., 0], p[..., 2], p[..., 1] - floor_mh]).T * 0.1 if np.ndim(p) > 1 else \
        np.array([-p[0], p[2], p[1] - floor_mh]) * 0.1
    sh_mh = conv(J['upperarm01.R____head'])[2]
    s = 1.45 / sh_mh                                                          # the user's shoulders 1.45 m high (the bags)
    P = lambda n: conv(J[n]) * s
    used = np.unique(np.array(faces).ravel())
    remap = -np.ones(len(V), int)
    remap[used] = np.arange(len(used))
    verts = conv(V[used]) * s
    tris = []
    for f in faces:
        f = [remap[i] for i in f]
        tris += [[f[0], f[1], f[2]], [f[0], f[2], f[3]]]
    tris = np.array(tris, np.int32)
    # weights per twin body: a dense matrix (vertices x bodies), normalised per vertex
    bodies = sorted({body_of(b) for b in W})
    bi = {b: k for k, b in enumerate(bodies)}
    Wm = np.zeros((len(verts), len(bodies)))
    for bone, lst in W.items():
        for vi, w in lst:
            if remap[vi] >= 0:
                Wm[remap[vi], bi[body_of(bone)]] += float(w)
    Wm /= np.maximum(Wm.sum(1, keepdims=True), 1e-9)
    # bind poses, the run-time conventions of twin_body.py
    right, up = np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0])
    hip_c = (P('upperleg01.L____head') + P('upperleg01.R____head')) / 2
    bind = {'body': (hip_c - up * 0.02, np.eye(3)),
            'neck': None, 'head': (P('head____head') + np.array([0.0, 0.02, 0.045]), np.eye(3))}
    seg = lambda a, b, ref: ((a + b) / 2, frame(b - a, ref))
    bind['neck'] = seg(P('neck01____head'), P('head____head'), right)
    shl, shr = P('upperarm01.L____head'), P('upperarm01.R____head')
    bind['chest'] = ((shl + shr) / 2, chest_frame(shl, shr, P('neck01____head') - hip_c))
    for sd, S in (('l', 'L'), ('r', 'R')):
        sh, el, wr = P(f'upperarm01.{S}____head'), P(f'lowerarm01.{S}____head'), P(f'wrist.{S}____head')
        bind[f'upper_arm_{sd}'] = seg(sh, el, right)
        bind[f'forearm_{sd}'] = seg(el, wr, right)
        hp, kn, an = P(f'upperleg01.{S}____head'), P(f'lowerleg01.{S}____head'), P(f'foot.{S}____head')
        bind[f'thigh_{sd}'] = seg(hp, kn, right)
        bind[f'shin_{sd}'] = seg(kn, an, right)
        to = P(f'toe3-1.{S}____head')
        yv = np.r_[(to - an)[:2], 0.0]
        yv /= np.linalg.norm(yv)
        bind[f'foot_{sd}'] = (np.r_[((an + to) / 2)[:2], 0.045], np.column_stack([np.cross(yv, up), yv, up]))
    # both hands as the twin's palm frame (x wrist -> middle knuckle, z = the palm's normal; y towards the little finger on the right
    # hand, towards the index on the left: twin_body.fingers), the phalanges as its bones; and each hand as the hanging hand
    # (twin_body: the 13 cm bone from the wrist), so the hand that does not offer follows that body (twin_body.skin_hands)
    for sd, S in (('l', 'L'), ('r', 'R')):
        wr, m3 = P(f'wrist.{S}____head'), P(f'finger3-1.{S}____head')
        x = (m3 - wr) / np.linalg.norm(m3 - wr)
        y = P(f'finger5-1.{S}____head') - P(f'finger2-1.{S}____head')
        y = y if sd == 'r' else -y
        y = y - (y @ x) * x
        y /= np.linalg.norm(y)
        Rh = np.column_stack([x, y, np.cross(x, y)])
        bind[f'h{sd}'] = (m3 - 0.025 * x, Rh)
        for n, fname in FINGER.items():
            for k in range(3):
                a, b = P(f'finger{n}-{k + 1}.{S}____head'), P(f'finger{n}-{k + 1}.{S}____tail')
                bind[f'f{sd}_{fname}_{k}'] = seg(a, b, Rh[:, 1])
        bind[f'hang_{sd}'] = seg(wr, wr + 0.13 * x, right)
    # 26/11: the garments' edges by geometry in the rest pose (straight hem, collar, cuffs, ankles, hairline). One MuJoCo skin has one
    # colour, so the triangles crossing an edge are CUT on it (new vertices on the edges, their weights interpolated): straight edges
    # instead of one triangle's staircase
    belt = hip_c[2] + 0.10
    head_c = bind['head'][0]
    eye_z = (P('eye.L____head')[2] + P('eye.R____head')[2]) / 2 - head_c[2] if 'eye.L____head' in J else 0.02
    collar = P('neck01____head')[2] + 0.005
    ankle = {sd: P(f'foot.{S}____head')[2] + 0.03 for sd, S in (('l', 'L'), ('r', 'R'))}
    cuff = {sd: (P(f'lowerarm01.{S}____head'), P(f'wrist.{S}____head')) for sd, S in (('l', 'L'), ('r', 'R'))}

    def cuff_t(v, sd):
        a, b = cuff[sd]
        return (v - a) @ (b - a) / ((b - a) @ (b - a))

    def hairline(v):
        h = v - head_c
        back = np.clip(-h[..., 1] / 0.09, 0.0, 1.0)
        front = np.clip(h[..., 1] / 0.08, 0.0, 1.0)
        return h[..., 2] - (eye_z + 0.045 + 0.02 * front - 0.10 * back)

    V_, W_, T_ = list(verts), list(Wm), [list(t) for t in tris]
    own = lambda k: bodies[int(np.argmax(W_[k]))]
    CUTS = [(lambda v: v[..., 2] - belt, ('body', 'thigh_l', 'thigh_r')),
            (lambda v: v[..., 2] - collar, ('body', 'chest', 'neck')),
            (lambda v: cuff_t(v, 'l') - 0.93, ('forearm_l', 'hl')),
            (lambda v: cuff_t(v, 'r') - 0.93, ('forearm_r', 'hr')),
            (lambda v: v[..., 2] - ankle['l'], ('shin_l', 'foot_l')),
            (lambda v: v[..., 2] - ankle['r'], ('shin_r', 'foot_r')),
            (hairline, ('head',))]
    for f, owners in CUTS:
        cache, out_t = {}, []
        fv = lambda k: float(f(V_[k]))

        def mid(a, b):
            key = (min(a, b), max(a, b))
            if key not in cache:
                fa, fb = fv(a), fv(b)
                t = fa / (fa - fb)
                V_.append(V_[a] + t * (V_[b] - V_[a]))
                W_.append(W_[a] + t * (W_[b] - W_[a]))
                cache[key] = len(V_) - 1
            return cache[key]
        for t in T_:
            sg = [fv(k) > 0 for k in t]
            if all(sg) or not any(sg) or not any(own(k) in owners for k in t):
                out_t.append(t)
                continue
            # the lone vertex on its side, the two others: one triangle + one quad (two triangles), the orientation kept
            lone = next(i for i in range(3) if sg[i] != sg[(i + 1) % 3] and sg[i] != sg[(i + 2) % 3])
            a, b, c = t[lone], t[(lone + 1) % 3], t[(lone + 2) % 3]
            ab, ac = mid(a, b), mid(a, c)
            out_t += [[a, ab, ac], [ab, b, c], [ab, c, ac]]
        T_ = out_t
    verts, Wm, tris = np.array(V_), np.array(W_), np.array(T_, np.int32)

    def garment(v, o):
        if o in ('hl', 'hr') or o.startswith(('fl_', 'fr_')):
            return 'skin'
        if o.startswith('forearm'):
            return 'skin' if cuff_t(v, o[-1]) > 0.93 else 'sweater'
        if o == 'head':
            return 'hair' if hairline(v) > 0 else 'skin'
        if o == 'neck' or (o in ('body', 'chest') and v[2] > collar):
            return 'skin' if v[2] > collar else 'sweater'
        if o.startswith(('foot', 'shin')) and v[2] < ankle[o[-1]]:
            return 'shoes'
        if o.startswith('shin') or (o in ('body', 'thigh_l', 'thigh_r') and v[2] < belt):
            return 'trousers'
        return 'sweater'
    tri_g = []
    for t in tris:   # the triangle's centroid, the body that weighs most on the whole triangle
        tri_g.append(garment(verts[t].mean(0), bodies[int(np.argmax(Wm[t].sum(0)))]))
    tri_g = np.array(tri_g)
    out = dict(verts=verts.astype(np.float32), tris=tris, tri_garment=tri_g, scale=s,
               bodies=np.array(bodies), eye_l=P('eye.L____head') if 'eye.L____head' in J else np.zeros(3),
               eye_r=P('eye.R____head') if 'eye.R____head' in J else np.zeros(3))
    for body in bodies:
        ids = np.nonzero(Wm[:, bi[body]] > 1e-4)[0].astype(np.int32)
        out[f'v_{body}'], out[f'w_{body}'] = ids, Wm[ids, bi[body]].astype(np.float32)
        p, R = bind[body]
        out[f'bp_{body}'], out[f'bq_{body}'] = np.asarray(p, float), quat(R)
    # 26/11 (the user: "the neck looks sunk, the head bent down into it"): the neck from MakeHuman's own proportions on the chest
    # (twin_body: its base, direction and length in the chest's frame), not from the recorded neck keypoints
    pc_, Rc_ = bind['chest']
    nb_, nt_ = P('neck01____head'), P('head____head')
    out['neck_rel'], out['neck_dir'] = Rc_.T @ (nb_ - pc_), Rc_.T @ ((nt_ - nb_) / np.linalg.norm(nt_ - nb_))
    out['neck_len'] = float(np.linalg.norm(nt_ - nb_))
    out['sh_half'] = float(np.linalg.norm(shr - shl) / 2)   # the skin's shoulder joints (twin_body puts the recorded ones there)
    for sd in 'lr':
        p, R = bind[f'hang_{sd}']
        out[f'bp_hang_{sd}'], out[f'bq_hang_{sd}'] = np.asarray(p, float), quat(R)
    np.savez_compressed(os.path.join(SK, 'mh_skin.tmp.npz'), **out)   # then renamed: a twin starting now never reads half a file
    os.replace(os.path.join(SK, 'mh_skin.tmp.npz'), os.path.join(SK, 'mh_skin.npz'))
    print(f'skin: {len(verts)} vertices, {len(tris)} triangles, scale {s:.3f}, height {verts[:, 2].max():.2f} m, '
          f'{len(bodies)} bodies; garments {dict(zip(*np.unique(tri_g, return_counts=True)))}')


if __name__ == '__main__':
    build()
