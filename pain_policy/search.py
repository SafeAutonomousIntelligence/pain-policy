"""Optimization-based control with pain: no network, no training.

The arm has 7 joints, the task needs 5. At every new place, and when the pain changes, the search looks for the posture with the
lowest price and then moves there. Price of a posture = sum over the joints + the price of the way to it:

    pain     the pain that the joints will have in this posture. A joint that hurts is expensive to load and expensive to move
    gentle   the rival: every joint always costs its load squared, the pain is not told"""
import math

import torch

from . import pain
from .arms import SMOOTH
from .walkers import numbers


def spread_postures(kin, k=24, seed=3):
    """k postures without contact, far away from each other: the elbow on all sides"""
    q = kin.lo + 0.2 + (kin.hi - kin.lo - 0.4) * torch.rand(20000, 7, generator=torch.Generator().manual_seed(seed))
    R, p = kin.fk(q)
    x, z = kin.tool(R, p)
    q = q[(kin.clearance(R, p).min(1).values > 0.05) & (z[:, 2] < -0.6) & (x[:, 0] > 0.2) & (x[:, 2] > 0.05)]
    pick = [kin.home]
    for _ in range(k - 1):
        pick.append(q[torch.stack([(q - s)[:, :6].norm(dim=1) for s in pick]).min(0).values.argmax()])
    return torch.stack(pick)


class Search:
    def __init__(self, kin, price="pain", load=4.0):
        u = numbers("kuka_iiwa14")
        self.kin, self.price, self.load, self.links = kin, price, load, {}
        self.usual, self.effort = torch.tensor(u["torque"], dtype=torch.float), torch.tensor(u["effort"], dtype=torch.float)
        self.lo, self.hi = kin.lo + 0.08, kin.hi - 0.08
        self.hi[3] = -0.1                                           # the elbow stays on its side
        s = spread_postures(kin)
        self.starts = torch.cat([kin.home[None], s[s[:, 3] < -0.2][:5]])
        self.act, self.goal, self.key, self.since, self.sound = torch.zeros(1, 7), None, None, 0, None

    def look(self, q, target, bears):
        """price of every joint in the posture q, distance to the place, direction of the hand, free distance"""
        A, n = self.kin, len(q)
        if n not in self.links:
            self.links[n] = A.loaded(self.load, n)
        R, x = A.fk(q)
        g = A.gravity(R, x, self.links[n])
        if self.price == "gentle":
            g = A.gravity(*A.fk(q), self.links[n])                  # the same number again: it keeps the order of rounding of the stored runs
            y = 0.4 / 0.75 * (0.5 ** 0.25 * (g ** 2 + 1e-6).sqrt() / self.usual / self.effort).square()
        else:
            load = 0.5 ** 0.25 * (g ** 2 + 1e-6).sqrt() / self.usual / self.effort
            s = (load / bears.clamp(min=0.05) / pain.ALLOWED) ** 3
            s, dull = s / (1 + s), 0.2 * (1 - bears)
            y = (1 + (s / (1 - s)).clamp(max=10)) / (1 - dull) - 1
        p, z = A.tool(R, x)
        return y, (p - target).norm(dim=1), z[:, 2], A.clearance(R, x).min(1).values

    def search(self, starts, target, bears, origin, way=True, steps=110):
        """gradient descent from several postures at once; the cheapest one that reaches the place without contact wins"""
        A, K = self.kin, len(starts)
        t, b, o, c = target.expand(K, 3), bears.expand(K, 7), origin.expand(K, 7), math.cos(math.radians(28))

        def full(q, w):
            y, d, z, free = self.look(q, t, b)
            far = (y * ((q - o) ** 2 + 1e-4).sqrt()).sum(1) / 0.8 if way else 0.03 * (q - o).square().sum(1)
            return y.sum(1) + far, d, z, free, 0.2 * (y.sum(1) + far) + w * (60 * d + 40 * (z + c).clamp(min=0) + 40 * (0.05 - free).clamp(min=0))

        with torch.enable_grad():                                   # Adam
            q = starts.clamp(self.lo, self.hi).clone().requires_grad_()
            m, v = torch.zeros_like(q), torch.zeros_like(q)
            for i in range(steps):
                g, = torch.autograd.grad(full(q, 0.05 + 0.95 * min(1, i / (0.6 * steps)))[4].sum(), q)
                with torch.no_grad():
                    m, v = 0.9 * m + 0.1 * g, 0.99 * v + 0.01 * g * g
                    q -= (0.05 if i < 0.7 * steps else 0.006) * (m / (1 - 0.9 ** (i + 1))) / ((v / (1 - 0.99 ** (i + 1))).sqrt() + 1e-8)
                    q.copy_(q.clamp(self.lo, self.hi))
        with torch.no_grad():
            price, d, z, free, _ = full(q, 1.0)
            r = self.now.expand(K, 7)
            block = sum((A.clearance(*A.fk(r + s * (q - r))).min(1).values < 0.02).float() for s in (0.25, 0.5, 0.75))      # the straight way touches
            bad = (d - 0.02).clamp(min=0) * 1e3 + (z + math.cos(math.radians(32))).clamp(min=0) * 1e3 + (0.02 - free).clamp(min=0) * 1e3
            return q.detach()[(price + bad + 5 * block).argmin()][None]

    def plan(self, q, target, bears, new):
        self.now = q
        if new or self.sound is None:                               # first the best posture of a healthy arm ...
            self.sound = self.search(torch.cat([self.starts] + ([self.sound] if self.sound is not None else [])), target, torch.ones(1, 7), self.kin.home[None], way=False)
        turned = [self.sound + torch.tensor([[-0.7 * k, 0, k, 0, -0.5 * k, 0, 0]]) for k in (-1.4, -0.7, 0.7, 1.4)]
        starts = torch.cat([self.sound, q] + ([self.goal] if self.goal is not None else []) + turned)
        return self.search(starts, target, bears, self.goal if self.goal is not None else q)               # ... then the one with the lowest price

    def speeds(self, q, qd, goal, goal_speed, target, felt, gravity, R, p):
        A, bears = self.kin, 1 - felt[:, :7].clamp(0, 0.95)
        self.since += 1
        new = self.key is None or float((target - self.key[0]).abs().max()) > 1e-6
        if new or (self.since > 25 and float((bears - self.key[1]).abs().max()) > 0.1):
            self.goal, self.key, self.since = self.plan(q, target, bears, new), (target.clone(), bears.clone()), 0
        v = 3.0 * (self.goal - q)
        v = v * (1.3 / v.abs().max().clamp(min=1.3))
        x, _ = A.tool(R, p)
        e = target - x
        if float((self.goal - q).abs().max()) < 0.15 and float(e.norm()) < 0.08:                              # close: the hand goes exactly to the place
            J = A.jacobian(R, p)[:, :3]
            v = v + (J.transpose(1, 2) @ torch.linalg.solve(J @ J.transpose(1, 2) + 1e-3 * torch.eye(3), (4 * e)[..., None]))[..., 0]
        self.act = self.act + SMOOTH * ((v / A.vmax).clamp(-1, 1) - self.act)
        return self.act * A.vmax
