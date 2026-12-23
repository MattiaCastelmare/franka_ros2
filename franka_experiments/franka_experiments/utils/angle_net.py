"""23/12/2026 (twin, 406 closings on 42 offers: with both pads within 45 deg of the object's TRUE surface, the pads' friction cone, 98 % held,
beyond 60 %: the object squeezed out; 59 of the 65 lost closings were beyond, 53 of 69 already in the published grasp). The sides that count
are mostly unseen from above: normals (AUC 0.37) and the seen outline (0.65) do not tell, a small PointNet trained on the twin's true shapes
does (0.85-0.91 on held-out seeds). Input: the policy's observation (RL.observation) in the gripper's frame; output: probability that the
closing is within 45 deg. Trained by .hand_tmp/antic/angnet.py; three nets, each without two of the six seeds."""
import numpy as np
import torch
import torch.nn as nn


class AngleNet(nn.Module):
    def __init__(self):
        super().__init__()

        def f(a, b):
            return nn.Sequential(nn.Linear(a, b), nn.LayerNorm(b), nn.ReLU())
        self.a = nn.Sequential(f(8, 64), f(64, 128), f(128, 256))
        self.b = nn.Sequential(f(512, 128), nn.Dropout(0.2), nn.Linear(128, 1))

    def forward(self, x, m):
        h = self.a(x).masked_fill(~m[..., None], -1e4)
        top = h.max(1)[0].clamp(min=-10)
        mean = h.masked_fill(~m[..., None], 0).sum(1) / m.sum(1, keepdim=True).clamp(min=1)
        return self.b(torch.cat([top, mean], 1))[:, 0]


def features(obs, p, R):
    """(B, N, 8) and the mask of the points near the gripper; obs in 10 x m (RL.observation), p and R in its frame."""
    q = torch.einsum('bnj,bjk->bnk', obs[..., :3] / 10 - p[:, None], R) * 20
    m = (q.abs() < torch.tensor([.9, 1.3, 1.3], device=q.device)).all(-1)
    y = q[..., 1:2]
    return torch.cat([q, obs[..., 3:4], (q[..., :1].abs() < .21).float(), q[..., 2:3] - .2, y.abs(), q[..., :1] * y], -1), m


class AngleJudge:
    def __init__(self, path, device='cpu'):
        self.device, self.nets = device, []
        for sd in torch.load(path, map_location='cpu'):
            n = AngleNet()
            n.load_state_dict(sd)
            self.nets.append(n.to(device).eval())

    def good(self, obs, cv, A, p, R):
        """Probability of a closing within 45 deg for grasps p (n, 3), R (n, 3, 3) in the base frame."""
        P = torch.as_tensor((np.asarray(p) - cv) @ A, dtype=torch.float32, device=self.device)
        Q = torch.as_tensor(np.einsum('ji,njk->nik', A, np.asarray(R)), dtype=torch.float32, device=self.device)
        O = torch.as_tensor(np.asarray(obs), dtype=torch.float32, device=self.device)[None].expand(len(P), -1, -1)
        with torch.no_grad():
            x = features(O, P, Q)
            return torch.stack([torch.sigmoid(n(*x)) for n in self.nets]).mean(0).cpu().numpy()


def squarest_first(kinds, clear, good, enough, gain, prefer):
    """The order of the grasps: when the first is a face grasp ('box', 'across') under enough, the most probable one of the same kinds and
    clearance tier goes before it, if at least gain better; the rest keeps its order. No grasp is removed."""
    n = list(range(len(kinds)))
    if len(n) < 2 or kinds[0] not in ('box', 'across') or good[0] >= enough:
        return n
    same = [i for i in n[1:] if kinds[i] in ('box', 'across') and (clear[i] >= prefer or clear[0] < prefer)]
    if not same:
        return n
    b = max(same, key=lambda i: good[i])
    return [b] + [i for i in n if i != b] if good[b] >= good[0] + gain else n
