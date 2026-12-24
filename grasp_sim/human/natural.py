"""23-24/12/2026 (the user, on the offers of the benchmarks: "the cards are completely detached from the fingers", "almost all the offers are unnatural",
"look at the anatomy and at my videos in the lab"): how a person really holds what they hand over, solved on the VISIBLE hand.

The hand is the twin's own (MakeHuman skin, twin_body's phalanges), bent with the same linear blend skinning as MuJoCo's skin, so a contact here is a contact
in the picture and in the physics. An object is placed for its way of holding, moved until it rests on the skin, the fingers close on it joint by joint (each
joint stops when its phalanx touches), then the thumb is searched inside its ranges so that its pad meets the object on the side opposite to the fingers.

Ways (the user's pictures of 2/12 and the D405 images of his 11 offers of 22/12, run 165731):
  palm    resting between the palm and the fingers, never on the wrist, the fingers a little raised under it, the thumb relaxed beside it (ball, airpods);
  plate   flat and thin things by one end: the four fingers under it, the thumb on its top face, the rest out towards the robot (cards, phone, pen, stand, tape);
  fist    a handle across the palm, the fingers round it, the thumb over it, the free part out on the thumb's side (marker, screwdriver, bottle by its base);
  wrap    a container upright, the hand round its body;    handle   the cup by its handle, upright.
Ranges [deg]: MCP -10..90, PIP 0..105, DIP 0..70 with DIP about 2/3 of PIP (AAOS; Leijnse 2010); thumb CMC radial abduction 5..60, palmar abduction 0..50,
MCP 0..55, IP 0..75 (AAOS, Barakat 2013). Hand frame as grips.py (right hand: thumb at -y); the left hand is its mirror."""
import os

import numpy as np

from mh_skin import frame

HERE = os.path.dirname(os.path.abspath(__file__))
HL = 0.19
FINGERS = {'index': (0.027, (0.245, 0.143, 0.097)), 'middle': (0.009, (0.266, 0.170, 0.108)), 'ring': (-0.009, (0.244, 0.165, 0.107)), 'little': (-0.026, (0.204, 0.117, 0.093))}
THUMB = np.array((0.251, 0.196, 0.158)) * HL
THUMB_P0 = np.array([-0.035, -0.045, -0.003])
NAMES = ('index', 'middle', 'ring', 'little', 'thumb')
RELAX = np.radians((10.0, 16.0, 8.0))
FULL = np.radians((85.0, 100.0, 65.0))
TOUCH = 0.0005           # the skin's flesh gives this much [m]
INFLATE = 0.001          # the drawn skin is this much thicker than the mesh (twin_body.skin_xml: inflate)
X, Y, Z = np.eye(3)


def rot(axis, a):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


# ------------------------------------------------------------------------------------------------ the object: exact signed distance of its parts
def _qm(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class Obj:
    def __init__(self, parts):
        self.parts = [(k, np.asarray(s, float), np.asarray(p, float), _qm(q)) for k, s, p, q, *_ in parts]

    def sdf(self, P):
        """Signed distance [m] of the points P (object frame), negative inside."""
        best = np.full(len(P), np.inf)
        for kind, s, c, R in self.parts:
            q = (P - c) @ R
            if kind == 'sphere':
                d = np.linalg.norm(q, axis=1) - s[0]
            elif kind == 'capsule':
                q = q.copy()
                q[:, 2] -= np.clip(q[:, 2], -s[1], s[1])
                d = np.linalg.norm(q, axis=1) - s[0]
            elif kind == 'cylinder':
                e = np.stack([np.hypot(q[:, 0], q[:, 1]) - s[0], np.abs(q[:, 2]) - s[1]], 1)
                d = np.minimum(e.max(1), 0) + np.linalg.norm(np.maximum(e, 0), axis=1)
            elif kind == 'ellipsoid':
                k0, k1 = np.linalg.norm(q / s, axis=1), np.linalg.norm(q / s ** 2, axis=1)
                d = k0 * (k0 - 1) / np.maximum(k1, 1e-9)
            else:
                e = np.abs(q) - s[:3]
                d = np.minimum(e.max(1), 0) + np.linalg.norm(np.maximum(e, 0), axis=1)
            best = np.minimum(best, d)
        return best

    def normal(self, P, h=2e-4):
        g = np.stack([self.sdf(P + h * e) - self.sdf(P - h * e) for e in np.eye(3)], 1)
        return g / np.maximum(np.linalg.norm(g, axis=1, keepdims=True), 1e-9)


# ------------------------------------------------------------------------------------------------ the hand
def finger(name, c):
    y, r = FINGERS[name]
    p, a, out = np.array([0.02, -y, 0.0]), 0.0, []
    out.append(p)
    for k in range(3):
        a += c[k]
        p = p + r[k] * HL * np.array([np.cos(a), 0.0, np.sin(a)])
        out.append(p)
    return np.array(out)


def thumb(c):
    """(joints 4 x 3, the bend's direction) of (radial abduction, palmar abduction, turn of the bend, MCP, IP) [rad]."""
    az, el, psi, f1, f2 = c
    d = np.cos(el) * (np.cos(az) * X - np.sin(az) * Y) + np.sin(el) * Z
    b = np.cos(psi) * Z + np.sin(psi) * Y                              # from the palm's normal towards the fingers
    b = b - (b @ d) * d
    b /= np.linalg.norm(b)
    ax = np.cross(d, b)
    d1, d2 = rot(ax, f1) @ d, rot(ax, f1 + f2) @ d
    p1 = THUMB_P0 + THUMB[0] * d
    p2 = p1 + THUMB[1] * d1
    return np.array([THUMB_P0, p1, p2, p2 + THUMB[2] * d2]), ax


_T0 = None                                                              # the bend axis in the thumb's own frame at rest


def thumb_ref(a, b, ax):
    """The twist that keeps the thumb's nail opposite to its bend (its pad towards what it closes on: the CMC's pronation)."""
    global _T0
    if _T0 is None:
        P, ax0 = thumb(np.radians((40.0, 20.0, 34.0, 5.0, 5.0)))       # the relaxed thumb of twin_body (its bend: 0.6 z - 0.4 y)
        _T0 = float(np.arctan2(*(frame(P[3] - P[2], Y).T @ ax0)[[1, 0]]))
    d = (b - a) / np.linalg.norm(b - a)
    return rot(d, -_T0) @ ax


def thumb_ref_side(a, b, ax, side):
    """thumb_ref on either hand: the left one is the mirror (its skin bound with the same +y reference, its x axis mirrored to -x)."""
    if side != 'l':
        return thumb_ref(a, b, ax)
    M = np.array([1.0, -1.0, 1.0])
    return -M * thumb_ref(M * a, M * b, -M * np.asarray(ax))


class Hand:
    def __init__(self):
        z = np.load(os.path.join(HERE, 'skin', 'mh_skin.npz'), allow_pickle=True)
        V = np.asarray(z['verts'], float)
        self.bones = ['hr'] + [f'fr_{f}_{k}' for f in NAMES for k in range(3)]
        W = np.zeros((len(V), len(self.bones)))
        self.loc = []
        for j, b in enumerate(self.bones):
            W[np.asarray(z[f'v_{b}'], int), j] = np.asarray(z[f'w_{b}'], float)
        ids = np.where(W.sum(1) > 0.9)[0]
        self.W = W[ids] / W[ids].sum(1, keepdims=True)
        self.owner = self.W.argmax(1)
        for b in self.bones:
            self.loc.append((V[ids] - np.asarray(z[f'bp_{b}'], float)) @ _qm(z[f'bq_{b}']))
        self.use = {f: np.where(self.W[:, 1 + 3 * i:4 + 3 * i].sum(1) > 0.5)[0] for i, f in enumerate(NAMES)}
        self.palm_ids = np.where(self.W[:, 0] >= 0.5)[0]
        # the thumb's web moves with its metacarpal: not a contact of the thumb
        self.web = self.use['thumb'][self.owner[self.use['thumb']] < 14]
        self.use['thumb'] = self.use['thumb'][self.owner[self.use['thumb']] >= 14]

    def pose(self, ids, chains):
        """The skin's vertices ids with these fingers' joints ({name: (joints, axis or None)})."""
        out = self.W[ids, 0:1] * self.loc[0][ids]
        for i, f in enumerate(NAMES):
            cols = [1 + 3 * i + k for k in range(3)]
            if f not in chains or not self.W[ids][:, cols].any():
                continue
            P, ax = chains[f]
            for k, j in enumerate(cols):
                w = self.W[ids, j]
                on = w > 0
                if on.any():
                    a, b = P[k], P[k + 1]
                    R = frame(b - a, Y if ax is None else thumb_ref(a, b, ax))
                    out[on] += w[on, None] * (self.loc[j][ids[on]] @ R.T + 0.5 * (a + b))
        return out


_H = None


def hand():
    global _H
    if _H is None:
        _H = Hand()
    return _H


class Held:
    """An object (parts) at (t, R) in the hand, and the fingers on it."""

    def __init__(self, obj, R, t):
        self.o, self.R, self.t, self.H = obj, np.asarray(R, float), np.asarray(t, float), hand()
        self.c = {f: RELAX.copy() for f in NAMES[:4]}
        self.th = np.radians((42.0, 12.0, 34.0, 8.0, 10.0))

    def chains(self):
        d = {f: (finger(f, self.c[f]), None) for f in NAMES[:4]}
        d['thumb'] = thumb(self.th)
        return d

    def gap(self, V):
        return self.o.sdf((V - self.t) @ self.R) - INFLATE

    def skin_gap(self, f):
        """Per phalanx of the finger f: the least distance of its skin from the object."""
        ids = self.H.use[f]
        g = self.gap(self.H.pose(ids, {f: self.chains()[f]}))
        k = (self.H.owner[ids] - 1) % 3
        return np.array([g[k == j].min() if (k == j).any() else 9.0 for j in range(3)])

    def settle(self, d, which=('palm', 'index', 'middle', 'ring', 'little'), lo=-0.10, hi=0.14):
        """The object moved along d (out of the hand) until it just rests on the skin of `which`."""
        ch = self.chains()
        V = np.vstack([self.H.pose(self.H.palm_ids, ch) if w == 'palm' else self.H.pose(self.H.use[w], ch) for w in which])
        d = np.asarray(d, float) / np.linalg.norm(d)
        t0 = self.t.copy()
        f = lambda s: self.o.sdf((V - t0 - s * d) @ self.R).min() - INFLATE
        s = hi                                                          # from outside inwards: the first contact
        while s > lo and f(s) > 0.004:
            s -= max(0.002, 0.8 * f(s))
        a, b = s - 0.02, s + 0.003
        for _ in range(22):
            m = 0.5 * (a + b)
            a, b = (m, b) if f(m) < -TOUCH else (a, m)
        self.t = t0 + b * d
        return self

    def close(self, f, top, start=None, coupled=True):
        """The finger closes from `start` towards `top`: all its joints together, each one stopped (with those before it) when the skin beyond it touches."""
        start = RELAX if start is None else np.asarray(start, float)
        c = np.array(start, float)
        self.c[f] = c
        for _ in range(12):                                             # already in the object: opened (extended) until free
            if self.skin_gap(f).min() >= -TOUCH:
                break
            c -= np.radians((4.0, 2.0, 1.0))
            c[1:] = np.maximum(c[1:], 0.0)
        live, n = 0, 0
        top = np.asarray(top, float)
        step = (top - start) / max(np.degrees(np.abs(top - start)).max() / 3.0, 1.0)
        while live < 3 and n < 80:
            n += 1
            new = c.copy()
            new[live:] = np.minimum(c[live:] + step[live:], np.maximum(top[live:], c[live:]))
            if np.allclose(new, c):
                break
            self.c[f] = new
            g = self.skin_gap(f)
            if g.min() < -TOUCH:
                a, b = 0.0, 1.0                                         # the exact contact inside this step
                for _ in range(6):
                    m = 0.5 * (a + b)
                    self.c[f] = c + m * (new - c)
                    a, b = (a, m) if self.skin_gap(f).min() < -TOUCH else (m, b)
                c = c + a * (new - c)
                live = max(live, int(np.argmin(g))) + 1                 # the joints up to the phalanx that touches stay there
            else:
                c = new
            self.c[f] = c
        return self

    def seat(self, top, d=Z, start=None):
        """The fingers closed on the object; where the hand's own skin then enters it (the knuckles' skin bulges as the fingers bend) the object is
        moved out of the hand along d and the fingers closed again, until nothing enters."""
        for _ in range(6):
            for f in NAMES[:4]:
                self.close(f, top, start=start)
            ch = self.chains()
            g = self.gap(np.vstack([self.H.pose(self.H.palm_ids, ch)] + [self.H.pose(self.H.use[f][(self.H.owner[self.H.use[f]] - 1) % 3 == 0], ch) for f in NAMES[:4]])).min()
            if g >= -2.0 * TOUCH:
                break
            self.t = self.t - (g + TOUCH) * np.asarray(d, float)
        return self

    def solve_thumb(self, oppose=None, relaxed=False, seed=None, below=None):
        """The thumb's posture whose pad meets the object facing it, opposite to the fingers' contact (oppose: their mean normal, hand frame), as far
        as possible from its limits and out of the other fingers. below: (direction in the hand frame, limit [m]) the thumb stays under it: the free
        part of the object is left to the robot."""
        ids = self.H.use['thumb']
        own = self.H.owner[ids]
        dist = np.where(own == 15)[0]
        seg = {f: finger(f, self.c[f]) for f in NAMES[:4]}
        Q = np.vstack([np.linspace(p[k], p[k + 1], 6) for p in seg.values() for k in range(3)])
        best = None

        def run(az, el, psi, f1max=55.0, f2max=70.0):
            """Closed until it touches: (cost, posture)."""
            lo, hi, hit = 0.0, None, False
            g = lambda s: self.gap(self.H.pose(ids, {'thumb': thumb((az, el, psi, np.radians(5 + s * (f1max - 5)), np.radians(5 + s * (f2max - 5))))}))
            if g(0.0).min() < -TOUCH:
                return 1e3, None
            for s in np.linspace(0.125, 1.0, 8):
                if g(s).min() < -TOUCH:
                    hi, hit = s, True
                    break
                lo = s
            if hit:
                for _ in range(6):
                    m = 0.5 * (lo + hi)
                    lo, hi = (lo, m) if g(m).min() < -TOUCH else (m, hi)
            if relaxed:
                lo = min(lo, 0.12)
            c = np.array((az, el, psi, np.radians(5 + lo * (f1max - 5)), np.radians(5 + lo * (f2max - 5))))
            P, ax = thumb(c)
            V = self.H.pose(ids, {'thumb': (P, ax)})
            gg = self.gap(V)
            comfort = 0.5 * ((np.degrees(az) - 35) / 25) ** 2 + 0.5 * ((np.degrees(el) - 25) / 25) ** 2 + 0.3 * ((np.degrees(c[3]) - 18) / 25) ** 2 \
                + 0.3 * ((np.degrees(c[4]) - 20) / 30) ** 2 + 0.3 * ((np.degrees(psi) - 45) / 30) ** 2
            clash = max(0.0, 0.019 - min(np.linalg.norm(Q[:, None] - np.linspace(P[1], P[3], 9), axis=2).min(), 0.019)) / 0.004
            web = 2.0 * max(0.0, -TOUCH - self.gap(self.H.pose(self.H.web, {'thumb': (P, ax)})).min()) / 0.001   # the ball of the thumb in the object
            if relaxed:
                return comfort + 5 * clash + web, c
            k = dist[np.argmin(gg[dist])]
            n = self.R @ self.o.normal(((V[k] - self.t) @ self.R)[None])[0]
            b2 = np.cross(ax, (P[3] - P[2]) / np.linalg.norm(P[3] - P[2]))   # where the pad looks
            cost = comfort + 1.5 * clash + web + 2.0 * min(gg[dist].min() / 0.002, 8.0) + 3.0 * (1.0 + b2 @ n)
            if oppose is not None:
                cost += 4.0 * (1.0 + n @ oppose)
            if below is not None:
                cost += 2.0 * max(0.0, float((V @ below[0]).max()) - below[1]) / 0.005
            return cost, c

        grid = [(a, e, p) for a in (10, 22, 34, 46, 58) for e in (4, 16, 28, 40, 50) for p in (20, 50, 80)]
        for a, e, p in grid:
            q = run(*np.radians((a, e, p)))
            if q[1] is not None and (best is None or q[0] < best[0]):
                best = (*q, (a, e, p))
        if best is None:
            return 1e3
        for h in (6.0, 3.0):
            a, e, p = best[2]
            for da, de, dp in [(h, 0, 0), (-h, 0, 0), (0, h, 0), (0, -h, 0), (0, 0, 2 * h), (0, 0, -2 * h), (h, h, 0), (-h, -h, 0), (h, -h, 0), (-h, h, 0)]:
                q3 = (np.clip(a + da, 5, 60), np.clip(e + de, 0, 50), np.clip(p + dp, 0, 90))
                q = run(*np.radians(q3))
                if q[1] is not None and q[0] < best[0]:
                    best = (*q, q3)
        self.th = best[1]
        return best[0]

    def contacts(self, tol=0.0025):
        """{finger or 'palm': (least gap, mean contact point, mean outward normal of the object there)}, hand frame."""
        ch, out = self.chains(), {}
        for f in NAMES + ('palm',):
            V = self.H.pose(np.r_[self.H.palm_ids, self.H.web] if f == 'palm' else self.H.use[f], ch)
            g = self.gap(V)
            on = g < tol
            if on.any():
                n = self.o.normal((V[on] - self.t) @ self.R) @ self.R.T
                m = n.mean(0)
                out[f] = (float(g.min()), V[on].mean(0), m / max(np.linalg.norm(m), 1e-9))
            else:
                out[f] = (float(g.min()), None, None)
        return out

    def result(self, posture, palm, pose, **kw):
        ch = self.chains()
        return dict(posture=posture, palm=palm, t=self.t.copy(), R=self.R.copy(), pose=pose, grip=ch['thumb'][0][3], thumb_axis=ch['thumb'][1],
                    chain={f: ch[f][0] for f in NAMES}, contacts=self.contacts(), **kw)


def free_part(h, V, d):
    """How much of the object [m] is out past the hand's skin along d (hand frame)."""
    ch = h.chains()
    S = np.vstack([h.H.pose(h.H.use[f], ch) for f in NAMES] + [h.H.pose(h.H.palm_ids, ch)])
    return float(((V @ h.R.T + h.t) @ d).max() - (S @ d).max())


# ------------------------------------------------------------------------------------------------ the ways of holding
def axes(V):
    """(centre, unit axes thin / middle / long, extents) of the object's bounding box, on its own axes when they fit."""
    ext = np.ptp(V, axis=0)
    i = np.argsort(ext, kind='stable')
    E = np.eye(3)[:, i]
    return 0.5 * (V.min(0) + V.max(0)), E, ext[i]


def align(a_o, a_h, b_o, b_h):
    def basis(a, b):
        a = np.asarray(a, float) / np.linalg.norm(a)
        b = np.asarray(b, float) - (np.asarray(b, float) @ a) * a
        b /= np.linalg.norm(b)
        return np.column_stack([a, b, np.cross(a, b)])
    return basis(a_h, b_h) @ basis(a_o, b_o).T


def palm(o, V, rng, upright, cx=0.030, curl=(24.0, 30.0, 15.0)):
    c, E, ext = axes(V)
    if upright:
        R = rot(Z, rng.uniform(0, 2 * np.pi))
    else:
        R = rot(Z, np.radians(rng.uniform(-20, 20))) @ align(E[:, 0], Z, E[:, 2], X)
    P = (V - c) @ R.T
    half = 0.5 * np.ptp(P[:, 0])
    x = np.clip(cx + rng.uniform(-0.005, 0.005), half - 0.055, 0.055)   # its near end never on the wrist (the crease is at x -7.5 cm)
    h = Held(o, R, np.array([x, rng.uniform(-0.004, 0.004), 0.0]) - R @ c)
    h.settle(Z)
    round_ = ext[0] > 0.8 * ext[1]                                      # a ball, a can on its side: the fingers come up a little more, it cannot roll away
    top = np.radians((34.0, 38.0, 20.0) if round_ and not upright else curl)
    h.seat(top)
    h.solve_thumb(relaxed=True)
    return h.result('flat', 'UP', 'palm')


def plate(o, V, rng, near=None, la=None, y=None, thetas=(30.0, 40.0, 50.0), ins=(-0.012, 0.0, 0.012, 0.024), thin=None):
    """Held by one end between the thumb (top face) and the fingers (under it), the rest out ahead of the fingertips."""
    c, E, ext = axes(V)
    la = E[:, 2] if la is None else np.asarray(la, float)
    th = E[:, 0] if thin is None else np.asarray(thin, float)
    sd = float(near if near is not None else rng.choice([-1.0, 1.0]))   # the held end: on the +la or on the -la side
    out = -sd * la
    s = (V - c) @ out
    wid = np.ptp((V - c)[s < s.min() + 0.04] @ np.cross(la, th))
    y = (-0.018 if wid < 0.03 else -0.006) if y is None else y          # a thin one between the index and the middle finger, a wide one on all of them
    best = None
    # 24/12: a short object (key, lighter, coaster) is held with the fingertips, so that at least 4 cm are left to the robot
    for td, ins_ in [(td, ins) for td in thetas] + [(td, (0.036, 0.046, 0.056)) for td in thetas]:
        if ins_ is not ins and best is not None and best[3] >= min(0.04, 0.5 * ext[2]):
            break
        a = np.radians(td)
        l, n = np.array([np.cos(a), 0, np.sin(a)]), np.array([-np.sin(a), 0, np.cos(a)])
        pre = np.array((0.62, 0.30, 0.10)) * a
        pip = finger('middle', pre)[1]
        for d in ins_:
            R = align(out, l, th, n)
            h = Held(o, R, np.zeros(3))
            h.c = {f: pre.copy() for f in NAMES[:4]}
            e = R @ (c + s.min() * out)                                  # the held end, on the object's axis
            h.t = np.array([0, y, 0]) + (pip @ l + d) * l - (e - (e @ n) * n) + 0.05 * n
            h.settle(n, which=('palm', 'index', 'middle', 'ring', 'little'), lo=-0.12, hi=0.03)
            h.seat(pre + np.radians((14.0, 30.0, 16.0)), n, start=pre - np.radians((3.0, 0.0, 0.0)))
            co = h.contacts()
            under = [co[f][2] for f in NAMES[:4] if co[f][2] is not None]
            if not under:
                continue
            m = np.mean(under, 0)
            cost = h.solve_thumb(oppose=m / np.linalg.norm(m))
            free = free_part(h, V, l)                                   # what the robot can take, past the fingertips
            cost += 1.0 * (4 - len(under)) + 60.0 * max(0.0, 0.05 - free) + 100.0 * max(0.0, min(0.03, 0.4 * ext[2]) - free) + 0.02 * abs(td - 35.0)
            if best is None or cost < best[0]:
                best = (cost, h, td, free)
    if best is None:
        return None
    cost, h, td, free = best
    return h.result('pinch', 'SIDE', f'plate{td:.0f}', cost=cost, free=free)


FIST_DEG = 55.0                                                         # the handle's axis from the fingers' direction, across the palm
FIST_AXIS = np.array([np.cos(np.radians(FIST_DEG)), -np.sin(np.radians(FIST_DEG)), 0.0])


def fist(o, V, rng, near=None, la=None, holds=(0.022, 0.032, 0.042)):
    """A handle in the fist: its held end at the little finger's side, the free part out past the thumb and the index."""
    c, E, ext = axes(V)
    la = E[:, 2] if la is None else np.asarray(la, float)
    best = None
    ends = [near] if near is not None else list(rng.permutation([-1.0, 1.0]))
    for sd in ends:
        out = -sd * la
        s = (V - c) @ out
        for flat, hold in [(q, h_) for q in ((E[:, 0], 1.0), (E[:, 1], 1.0))[:2 if ext[1] > 1.3 * ext[0] else 1] for h_ in holds]:
            R = align(out, FIST_AXIS, flat[0], Z)
            g = c + (s.min() + hold) * out                              # the held part's centre
            near_v = V[np.abs((V - c) @ out - (s.min() + hold)) < 0.03]
            if len(near_v):
                q = near_v - c
                g = c + (s.min() + hold) * out + (q - np.outer(q @ out, out)).mean(0)
            r = 0.5 * max(np.ptp((near_v - g) @ np.cross(out, flat[0])), 0.01) if len(near_v) else 0.02
            h = Held(o, R, np.array([0.008, 0.002, 0.0]) - R @ g)
            h.settle(Z)
            h.seat(FULL)
            co = h.contacts(0.004)
            n_f = sum(co[f][2] is not None for f in NAMES[:4])
            if n_f == 0 or r > 0.045:
                continue
            # 24/12 (the user: "bottle and banana: held closer to the base, so that you leave a free part"): the nearer the held end the better,
            # as long as the fingers are on it
            end = float(((V @ R.T + h.t) @ FIST_AXIS).max())            # 24/12 (his bottle in the lab: 15 of its 22 cm free, the thumb across it)
            want = min(0.15, 0.65 * ext[2])
            cost = 0.5 * h.solve_thumb(oppose=None, below=(FIST_AXIS, end - want)) + 2.0 * (4 - n_f) + (0 if co['palm'][2] is not None else 4.0)
            free = free_part(h, V, FIST_AXIS)
            cost += 100.0 * max(0.0, want - free)
            if best is None or cost < best[0]:
                best = (cost, h, free)
        if best is not None and near is None and best[0] < 9.0:
            break
    return None if best is None else best[1].result('power', 'SIDE', 'nfist', cost=best[0], free=best[2])


def upright_fist(o, V, rng, x_out, centre, z_at, flip=False, free=0.0):
    """A container with its +z on the thumb's side: x_out (object x sign) away from the palm, `centre` (object frame) at the palm's middle, at the height z_at.
    free: how much of its top [m] stays out of the hand (24/12, the user: "slide the hand a little towards the lower part, not the base, so that some
    of the upper part is left uncovered"): the hand is slid down its side by up to 4 cm and the thumb goes round the body, not up along it."""
    zl, xl = -Y, x_out * Z
    R = np.column_stack([xl, np.cross(zl, xl), zl])
    if flip:                                                            # its other end up
        R = R @ np.diag([1.0, -1.0, -1.0])
    best = None
    for down in ((0.0, 0.01, 0.02, 0.03, 0.04) if free else (0.0,)):
        g = np.array([*centre, z_at + (down if flip else -down)], float)
        for x in (0.004, 0.014, 0.024):
            h = Held(o, R, np.array([x, 0.0, 0.0]) - R @ g)
            h.settle(Z)
            h.seat(FULL)
            co = h.contacts(0.004)
            on = [co[f][2] is not None for f in NAMES[:4]]
            top = float((V @ R.T + h.t)[:, 1].min())                    # the object's top (hand frame, -Y up)
            cost = 0.5 * h.solve_thumb(below=(-Y, -top - free) if free else None) + 3.0 * (4 - sum(on))
            if free:
                ch = h.chains()
                under = max(float(h.H.pose(h.H.use[f], ch)[:, 1].max()) for f in NAMES[:4]) - float((V @ R.T + h.t)[:, 1].max())   # the fingers past the base: a little finger's worth
                cost += 1.0 * max(0.0, free - free_part(h, V, -Y)) / 0.005 + 0.5 * down / 0.01 + 2.0 * max(0.0, under - 0.028) / 0.005 - 2.0 * (on[:3] == [True] * 3 and not on[3])
            if best is None or cost < best[0]:
                best = (cost, h)
    return best[1].result('power', 'SIDE', 'fist', cost=best[0], free=free_part(best[1], V, -Y))


# which end the person keeps (the object's own z): the shaft of the screwdriver, the base of the bottle, the handle of spoon and spatula...
NEAR_Z = {'screwdriver': -1.0, 'bottle': -1.0, 'l_bottiglia': -1.0, 'l_telefono': -1.0, 'l_carte': -1.0, 'l_penna': -1.0, 'l_cavalletto': -1.0, 'hammer': -1.0, 'z_bottle_small': -1.0}
HANDLES = {'cup': (0.077, 0.050), 'l_tazza': (0.070, 0.042)}            # the handle bar's x, the body's radius
LAB = {'lab_cavalletto': 'plate', 'lab_airpods_palmo': 'tips', 'lab_airpods_dita': 'tips', 'lab_nastro': 'plate', 'lab_telefono': 'plate', 'lab_carte': 'plate',
       'lab_penna': 'plate', 'lab_bottiglia': 'fist', 'lab_tazza_corpo': 'wrap', 'lab_tazza_manico': 'handle', 'lab_palla': 'palm'}
TABLE = os.path.join(HERE, 'natural_grips.json')                        # VARIANTS solved grips per object and way (a grip takes 1-5 s: never inside the twin)
VARIANTS = 4
_TABLE = None


def key(name, parts, mode):
    import hashlib
    return f'{name}|{mode}|' + hashlib.md5(repr([(k, tuple(np.round(s, 5)), tuple(np.round(p, 5)), tuple(np.round(q, 4))) for k, s, p, q, *_ in parts]).encode()).hexdigest()[:8]


def place(name, parts, V, mode, rng, upright=False, near_z=()):
    """One of the solved grips of the table (drawn with rng), or a new solution when the object is not in it."""
    global _TABLE
    if _TABLE is None:
        import json
        _TABLE = json.load(open(TABLE)) if os.path.exists(TABLE) else {}
    got = _TABLE.get(key(name, parts, mode))
    if got:
        g = got[int(rng.integers(len(got)))]
        return dict(g, t=np.asarray(g['t']), R=np.asarray(g['R']), grip=np.asarray(g['grip']), thumb_axis=np.asarray(g['thumb_axis']))
    return solve(name, parts, V, mode, rng, upright, near_z)


def solve(name, parts, V, mode, rng, upright=False, near_z=()):
    """The right hand's grip of the object for this way of offering, or None. mode: palm, pinch, onfingers, fist, fist_base, lab_*."""
    o, V = Obj(parts), np.asarray(V, float)
    near = NEAR_Z.get(name, -1.0 if name in near_z else None)
    la = Z if near is not None else None
    way = LAB.get(mode, {'pinch': 'plate', 'onfingers': 'plate', 'fist_base': 'fist'}.get(mode, mode))
    if mode == 'onfingers' and np.sort(np.ptp(V, axis=0))[0] > 0.045:   # the thumb does not reach over a bottle: its base in the fist, as in the lab
        way, upright = 'fist', False
    upright = upright and mode not in ('fist_base', 'onfingers')
    if way == 'palm':
        return palm(o, V, rng, upright and mode == 'palm', cx=0.040 if mode.startswith('lab_') else 0.030)
    if way == 'plate':
        return plate(o, V, rng, near, la)
    if way == 'tips':                                                   # his photos of the case: its long edge across the fingertips, the thumb against them, nearly all of it out
        return plate(o, V, rng, near, axes(V)[1][:, 1], thetas=(75.0,), ins=(0.040,))
    if way == 'handle' or (way == 'fist' and name in HANDLES):
        x = HANDLES.get(name, (0.077, 0.05))[0]
        return upright_fist(o, V, rng, -1.0, (x, 0.0), 0.0)
    if mode == 'wrap':                                                  # 24/12: upright in the closed hand like a stick, held near its base (a tool: by its thin end), the rest out above the thumb
        z0, z1 = V[:, 2].min(), V[:, 2].max()
        wide = [np.ptp(V[on][:, :2], axis=0).max() for on in (V[:, 2] < z0 + 0.03, V[:, 2] > z1 - 0.03)]
        flip = near is None and wide[0] > 1.3 * wide[1]
        return upright_fist(o, V, rng, 1.0, (0.0, 0.0), z1 - 0.05 if flip else z0 + 0.05, flip, free=min(0.04, (z1 - z0) / 3))
    if way == 'wrap' or (way == 'fist' and upright):
        body = V if name not in HANDLES else V[V[:, 0] < HANDLES[name][1]]
        return upright_fist(o, V, rng, 1.0, (0.0, 0.0), float(np.percentile(body[:, 2], 38)), free=min(0.04, np.ptp(body[:, 2]) / 3))
    if way == 'fist':
        r = fist(o, V, rng, near, la)
        if r is not None and r['free'] >= 0.04:
            return r
        p = plate(o, V, rng, near, la)                                  # too short for a fist: it would leave nothing to the robot; by one end, thumb and fingers
        return p if p is not None and (r is None or p['free'] > r['free'] + 0.015) else r
    return None
