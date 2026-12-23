"""23/12/2026 (twin, 502 decisions of the rules with their real clouds: the first grasp wrong 169 times, 154 for its place or width, 21 for
the angle): a small PointNet that says how far the object's true middle is from the grasp along the closing, from the cloud the camera gives.
Whole families of objects left out, rim grasps apart: the fingers on the object's two sides 81 -> 88 % of the first grasps with at most 1 cm,
the error's 90th percentile 1.80 -> 1.01 cm. Never for a rim grasp: the middle there is the hole."""
import numpy as np
import torch
import torch.nn as nn

OBJ, HAND = 192, 64


def features(obj, hand, p, R, rng):
    """The cloud and the hand in the gripper's frame (OBJ + HAND, 4), the vertical there, what is seen between the fingers (cm: middle,
    width); None with too few points."""
    c, h = (obj - p) @ R, (hand - p) @ R
    c, h = c[(np.abs(c) < [.04, .07, .06]).all(1)], h[(np.abs(h) < [.04, .09, .09]).all(1)]
    if len(c) < 20:
        return None
    c = c[rng.choice(len(c), OBJ, len(c) < OBJ)]
    h = h[rng.choice(len(h), HAND, len(h) < HAND)] if len(h) else np.zeros((HAND, 3)) - 1
    v = c[(np.abs(c[:, 0]) < .0105) & (c[:, 2] < .010) & (c[:, 2] > -.012), 1]
    lo, hi = np.percentile(v if len(v) > 4 else c[:, 1], (1, 99))
    x = np.r_[np.c_[20 * c, np.zeros(OBJ)], np.c_[20 * h, np.ones(HAND)]].astype(np.float32)
    return x, R[2].astype(np.float32), np.array([50 * (lo + hi), 100 * (hi - lo)], np.float32)


class ShiftNet(nn.Module):
    def __init__(self):
        super().__init__()
        self.a = nn.Sequential(nn.Linear(4, 64), nn.ReLU(), nn.Linear(64, 128), nn.ReLU(), nn.Linear(128, 256))
        self.b = nn.Sequential(nn.Linear(261, 128), nn.ReLU(), nn.Dropout(.3), nn.Linear(128, 2))

    def forward(self, x, g, seen):
        return seen + self.b(torch.cat([self.a(x).max(1)[0], g, seen], 1))


class Shifter:
    def __init__(self, path, most, device='cpu'):
        self.most, self.device, self.nets = float(most), device, []
        for sd in torch.load(path, map_location='cpu'):
            n = ShiftNet()
            n.load_state_dict(sd)
            self.nets.append(n.to(device).eval())

    def middle(self, obj, hand, P, R):
        """The object's middle along each grasp's closing (m, at most `most`); 0 where too little is seen."""
        rng, out = np.random.default_rng(0), np.zeros(len(P))
        F = [features(obj, hand, np.asarray(p), np.asarray(B), rng) for p, B in zip(P, R)]
        k = [i for i, f in enumerate(F) if f is not None]
        if k:
            x = [torch.as_tensor(np.stack([F[i][j] for i in k]), device=self.device) for j in range(3)]
            with torch.no_grad():
                out[k] = torch.stack([n(*x)[:, 0] for n in self.nets]).mean(0).cpu().numpy() / 100
        return np.clip(out, -self.most, self.most)


def shift(pick, middle, clearance, free, prefer):
    """The grasps moved along their closing by middle(P, R); a rim grasp stays. All of it or half, if the hand stays as far as it was (or
    beyond prefer) and the open fingers are free of the object. Returns the new list and how far each one went (m)."""
    out, moved = list(pick), np.zeros(len(pick))
    k = [i for i, c in enumerate(pick) if c.get('kind') != 'rim']
    if not k:
        return out, moved
    for i, d in zip(k, middle([pick[i]['p'] for i in k], [pick[i]['R'] for i in k])):
        c = pick[i]
        for s in (d, .5 * d):
            p = np.asarray(c['p']) + s * np.asarray(c['R'])[:, 1]
            near = clearance(p, c['R'], c.get('opening', .08))
            if abs(s) >= .001 and near >= min(c['clear'], prefer) and free(p, c['R'], c.get('opening', .08)):
                out[i], moved[i] = dict(c, p=p, clear=near), s
                break
    return out, moved
