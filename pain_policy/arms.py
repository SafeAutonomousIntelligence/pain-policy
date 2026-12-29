"""Two arms in MuJoCo: Franka Panda (policy from imitation learning) and KUKA iiwa 14 (optimization-based control, search.py).

Task: every 4 s a new place for the hand, hand down; on every second way an unknown load is in the hand (0 to 2 kg, KUKA 0 to 8 kg).

    a = Franka("pain_1", seed=0, seconds=60)        # robots/franka/policies/pain_1.npz
    a.felt[:] = pain.signal(dull, sharp)            # 14 numbers
    touched = a.step()                              # one physics step of 2 ms

Kin: kinematics, gravity torque and distances as batched torch code, the same equations as MuJoCo."""
import json
import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import torch

from .net import Net
from .walkers import ROBOTS

DT, HOLD = 0.02, 4.0                                  # s: control step, time per place
MARGIN = 0.05                                         # rad, wanted angles stay this far from the joint stops
SMOOTH = 0.3                                          # the wanted speed follows the policy with this share per step


def cross(a, b):
    return torch.stack([a[..., 1] * b[..., 2] - a[..., 2] * b[..., 1], a[..., 2] * b[..., 0] - a[..., 0] * b[..., 2], a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]], -1)


class Kin:
    """base, arm: free distance kept around base and upper arm [m]; elbow: link index and squared length of the upper arm"""
    base, elbow = 0.10, (2, 0.0998)

    def __init__(self, folder):
        t = lambda x: torch.tensor(x, dtype=torch.float32)  # noqa: E731
        for k, v in json.loads((ROBOTS / folder / "kinematics.json").read_text()).items():
            setattr(self, k, t(v))
        self.kp, self.kd, self.lim, self.vmax, self.home = (t(getattr(self, k)) for k in ("KP", "KD", "LIMIT", "SPEED", "HOME"))
        self.window = 1.2 * self.lim / self.kp        # wanted angle at most this far from the measured one
        s = self.hull(t)                              # spheres that stand for the hull: (link, place in the link frame, radius)
        self.sph_link, self.sph_pos, self.sph_r = torch.tensor([x[0] for x in s]), t([x[1] for x in s]), t([x[2] for x in s])

    def fk(self, q):
        """rotation [B, 7, 3, 3] and origin [B, 7, 3] of every link"""
        c, s = torch.cos(q), torch.sin(q)
        R, p, Rs, ps = None, None, [], []
        for i in range(7):
            A = self.rot[i]
            L = torch.stack([A[:, 0] * c[:, i:i + 1] + A[:, 1] * s[:, i:i + 1], A[:, 1] * c[:, i:i + 1] - A[:, 0] * s[:, i:i + 1], A[:, 2].expand(len(q), 3)], -1)
            if i == 0:
                R, p = L, self.pos[0].expand(len(q), 3)
            else:
                p = p + (R @ self.pos[i])
                R = R @ L
            Rs.append(R)
            ps.append(p)
        return torch.stack(Rs, 1), torch.stack(ps, 1)

    def tool(self, R, p):
        """tool point and the direction in which the hand points"""
        return p[:, 6] + R[:, 6] @ self.tcp, R[:, 6, :, 2]

    def jacobian(self, R, p):
        z, x = R[..., 2], p[:, 6] + R[:, 6] @ self.tcp
        return torch.cat([cross(z, x[:, None] - p), z], -1).transpose(1, 2)

    def loaded(self, load, n):
        """mass and centre of mass of the links with a load [kg] in the hand"""
        load = torch.full((n,), load)
        M = self.mass[6] + load
        c7 = (self.mass[6] * self.com[6] + load[:, None] * self.tcp.expand(n, 3)) / M[:, None]
        return torch.cat([self.mass.expand(n, 7)[:, :6], M[:, None]], 1), torch.cat([self.com.expand(n, 7, 3)[:, :6], c7[:, None]], 1)

    def gravity(self, R, p, links=None):
        """torque that holds the arm still [B, 7]"""
        m, c = links or (self.mass.expand(len(R), 7), self.com.expand(len(R), 7, 3))
        w = p + (R @ c[..., None])[..., 0]
        z = R[..., 2]
        mx = torch.flip(torch.cumsum(torch.flip(m[..., None] * w, [1]), 1), [1])
        ms = torch.flip(torch.cumsum(torch.flip(m, [1]), 1), [1])
        d = mx - ms[..., None] * p
        return 9.81 * (z[..., 0] * d[..., 1] - z[..., 1] * d[..., 0])

    def clearance(self, R, p):
        """free distance [B, n] of the hull to the table and to the arm's own base and upper arm"""
        c = p[:, self.sph_link] + (R[:, self.sph_link] @ self.sph_pos[..., None])[..., 0]
        table = c[..., 2] - self.sph_r
        t = c[:, 2:, 2].clamp(0.0, 0.36)
        base = (c[:, 2:] - torch.stack([torch.zeros_like(t), torch.zeros_like(t), t], -1)).norm(dim=-1) - self.sph_r[2:] - self.base
        k, long = self.elbow
        a, b = p[:, 1:2], p[:, k:k + 1]
        u = ((c[:, 4:] - a) * (b - a)).sum(-1) / long
        arm = (c[:, 4:] - a - u.clamp(0, 1)[..., None] * (b - a)).norm(dim=-1) - self.sph_r[4:] - 0.09
        return torch.cat([table, base, arm], 1)

    def limit_target(self, q, goal, v):
        """new wanted angles after one step with the wanted joint speed v, and the speed really asked for"""
        n = torch.clamp(goal + DT * torch.clamp(v, -self.vmax, self.vmax), q - self.window, q + self.window)
        n = torch.clamp(n, self.lo + MARGIN, self.hi - MARGIN)
        return n, ((n - goal) / DT).clamp(-self.vmax, self.vmax)


class PandaKin(Kin):
    KP, KD = [600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0], [50.0, 50.0, 50.0, 50.0, 30.0, 25.0, 15.0]            # joint impedance example of libfranka
    LIMIT, SPEED = [87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0], [1.5, 1.5, 1.5, 1.5, 2.0, 2.0, 2.0]                   # Nm, rad/s
    HOME = [0.0, -0.3, 0.0, -2.2, 0.0, 1.9, 0.785]

    def hull(self, t):
        s = [(2, (0.0, 0.0, 0.0), 0.09), (3, (0.0, 0.0, 0.0), 0.08), (4, (0.0, 0.06, -0.20), 0.065), (4, (0.0, 0.07, -0.08), 0.06), (5, (0.0, 0.0, 0.0), 0.08), (6, (0.0, 0.0, 0.05), 0.075)]
        return s + [(6, tuple((self.hand_rot @ t((0.0, y, 0.03)) + self.hand_pos).tolist()), 0.045) for y in (-0.075, 0.075)]


class KukaKin(Kin):
    KP, KD = [2400.0, 2400.0, 1600.0, 1600.0, 900.0, 400.0, 200.0], [160.0, 160.0, 110.0, 110.0, 60.0, 35.0, 20.0]
    LIMIT, SPEED = [320.0, 320.0, 176.0, 176.0, 110.0, 40.0, 40.0], [1.2, 1.2, 1.5, 1.2, 2.0, 2.0, 2.0]
    HOME = [0.0, 0.6, 0.0, -1.4, 0.0, math.pi - 2.0, 0.0]
    base, elbow = 0.12, (3, 0.1764)

    def hull(self, t):
        return [(3, (0.0, 0.0, 0.0), 0.10), (2, (0.0, 0.03, 0.12), 0.08), (4, (0.0, 0.03, 0.07), 0.085), (4, (0.0, 0.06, 0.15), 0.065), (5, (0.0, 0.0, 0.0), 0.09), (6, (0.0, 0.0, 0.0), 0.065),
                (6, (0.07, 0.0, 0.10), 0.055), (6, (-0.07, 0.0, 0.10), 0.055)]


def draw_places(n, gen):
    """places in front of the arm: 0.35 to 0.70 m from its axis, 0.03 to 0.45 m high"""
    u = torch.rand(n, 3, generator=gen)
    r = torch.sqrt(0.35 ** 2 + u[:, 0] * (0.70 ** 2 - 0.35 ** 2))
    a = (u[:, 1] - 0.5) * 2 * 0.9
    return torch.stack([r * torch.cos(a), r * torch.sin(a), 0.03 + 0.42 * u[:, 2]], 1)


# ---------------------------------------------------------------- controllers: wanted joint speeds [rad/s]

class Task:
    """Inverse kinematics: brings the tool to the place, hand down. Turning about the hand axis and the elbow stay free (2 of 7 joints)."""

    def __init__(self, kin):
        self.kin = kin

    def task(self, q, target):
        A = self.kin
        R, p = A.fk(q)
        x, z = A.tool(R, p)
        v = 4.0 * (target - x)
        v = v * (0.6 / v.norm(dim=1, keepdim=True).clamp(min=0.6))
        down = torch.zeros_like(z)
        down[:, 2] = -1
        w = cross(z, down)
        flip = ((z * down).sum(1, keepdim=True) < 0) & (w.norm(dim=1, keepdim=True) < 0.05)
        w = 4.0 * torch.where(flip, R[:, 6, :, 0], w)
        w = w * (1.5 / w.norm(dim=1, keepdim=True).clamp(min=1.5))
        J = A.jacobian(R, p)
        J = torch.cat([J[:, :3], (torch.eye(3) - z[:, :, None] * z[:, None]) @ J[:, 3:]], 1)
        Jp = torch.linalg.solve(J @ J.transpose(1, 2) + 1e-4 * torch.eye(6), J).transpose(1, 2)
        return (Jp @ torch.cat([v, w], 1)[..., None])[..., 0], Jp, J

    def bounded(self, v):
        return v / (v.abs() / self.kin.vmax).max(1, keepdim=True).values.clamp(min=1)


class Learned(Task):
    """A trained policy. Input: 46 numbers of the arm and the task, 14 of the pain."""

    def __init__(self, kin, file):
        super().__init__(kin)
        self.net, self.act = Net(file), torch.zeros(1, 7)

    @torch.no_grad()
    def speeds(self, q, qd, goal, goal_speed, target, felt, gravity, R, p):
        A = self.kin
        x, z = A.tool(R, p)
        want = torch.clamp(gravity + A.kp * (goal - q) + A.kd * (goal_speed - qd), -A.lim, A.lim) / A.lim
        f = torch.cat([q - A.home, qd * 0.3, (goal - q) / A.window, want, x - target, x, z, target[:, 2:], torch.atan2(target[:, 1:2], target[:, :1]), self.act], 1)
        self.act = self.act + SMOOTH * (self.net(torch.cat([f, felt], 1)).clamp(-1, 1) - self.act)
        u = self.act * A.vmax
        if not self.net.guided:
            return u
        v, Jp, J = self.task(q, target)               # the hand follows the task, the policy moves the arm where the hand does not notice
        return self.bounded(v + u - (Jp @ (J @ u[..., None]))[..., 0])


class Plain(Task):
    """The normal controller of the KUKA: inverse kinematics, the free joints drift to a little less load on all joints. No learning, no pain."""

    def __init__(self, kin, usual, load):
        super().__init__(kin)
        self.ref, self.load = torch.tensor(usual), load
        self.mid, self.half = (kin.lo + kin.hi) / 2, (kin.hi - kin.lo) / 2 - 0.05

    def cost(self, q):
        A = self.kin
        R, p = A.fk(q)
        H = (0.02 * (A.gravity(R, p, A.loaded(self.load, len(q))) / self.ref) ** 2).sum(1)
        H = H + 3 * ((0.06 - A.clearance(R, p)).clamp(min=0) / 0.06).square().sum(1)
        return H + 60 * (((q - self.mid).abs() / self.half) - 0.85).clamp(min=0).square().sum(1)

    def speeds(self, q, qd, goal, goal_speed, target, felt, gravity, R, p):
        with torch.no_grad():
            v, Jp, J = self.task(q, target)
        with torch.enable_grad():
            x = q.detach().requires_grad_(True)
            u = -torch.autograd.grad(self.cost(x).sum(), x)[0]
        with torch.no_grad():
            u = u - (Jp @ (J @ u[..., None]))[..., 0]
            return self.bounded(v + u * (1.2 / u.norm(dim=1, keepdim=True).clamp(min=1.2)))


# ---------------------------------------------------------------- the arms

class Arm:
    dt, weak = 0.002, [1, 3, 5]                       # weak joints of the test: shoulder, elbow, wrist
    TABLE = '<geom name="table" type="plane" size="2 2 0.1"/>'

    def __init__(self, policy="pain_1", seed=0, seconds=100.0, meshes=False, world=None, asset=""):
        self.kin = self.Kin(self.folder)
        self.m = m = mujoco.MjModel.from_xml_string(self.xml(meshes, world or self.TABLE, asset))
        self.d, self.law = mujoco.MjData(m), self.controller(policy)
        self.rng, gen = np.random.default_rng(5000 + seed), torch.Generator().manual_seed(5000 + seed)
        self.load, self.off = self.rng.uniform(0, self.most), self.rng.uniform(-0.015, 0.015, 3)
        self.places = draw_places(int(seconds / HOLD) + 1, gen)
        self.torque = np.array(self.kin.LIMIT)
        self.felt, self.limit, self.count = np.zeros(14), self.torque.copy(), 0
        self.kp, self.kd = np.array(self.kin.KP), np.array(self.kin.KD)
        self.hand, self.inertia, self.damping, self.v = m.body("load").id, m.dof_armature[:7].copy(), m.dof_damping[:7].copy(), np.arange(7)
        self.bodies, self.weight = [int(m.jnt_bodyid[j]) for j in range(7)], 1.0
        self.reset(self.rng.uniform(-0.1, 0.1, 7))

    def reset(self, noise=0.0):
        m, d = self.m, self.d
        d.qpos[:7] = self.kin.home.numpy() + noise
        self.prepare()
        self.goal, self.goal_speed, self.count = torch.tensor(d.qpos[:7][None], dtype=torch.float32), torch.zeros(1, 7), 0
        self.error, self.tilt = [], []
        mujoco.mj_forward(m, d)

    def step(self):
        """one physics step -> does the arm touch the table or itself?"""
        m, d, A = self.m, self.d, self.kin
        i = int(self.count * self.dt / HOLD + 1e-9)
        if self.count % round(HOLD / self.dt) == 0:
            w = self.load * (i % 2)
            m.body_mass[self.hand], m.body_inertia[self.hand], m.body_ipos[self.hand] = max(w, 1e-6), max(w * 6e-4, 1e-9), self.off
        if self.count % round(DT / self.dt) == 0:
            q, qd = (torch.tensor(x[:7][None], dtype=torch.float32) for x in (d.qpos, d.qvel))
            R, p = A.fk(q)
            g = A.gravity(R, p)
            v = self.law.speeds(q, qd, self.goal, self.goal_speed, self.places[i:i + 1], torch.tensor(self.felt[None], dtype=torch.float32), g, R, p)
            self.goal, self.goal_speed = A.limit_target(q, self.goal, v)
            d.ctrl[:7] = self.goal[0].numpy() + (g[0].numpy() + self.kd * self.goal_speed[0].numpy()) / self.kp
            x, z = A.tool(R, p)
            self.error.append(float((x - self.places[i]).norm()))
            self.tilt.append(float(torch.acos((-z[0, 2]).clamp(-1, 1))))
        m.actuator_gainprm[:7, 0], m.actuator_biasprm[:7, 1], m.actuator_biasprm[:7, 2] = self.kp, -self.kp, -self.kd
        m.actuator_forcerange[:7, 0], m.actuator_forcerange[:7, 1] = -self.limit, self.limit
        self.count += 1
        mujoco.mj_step(m, d)
        return d.ncon > 0

    def motors(self, forces=False):
        d = self.d
        return d.actuator_force[:7].copy(), d.qvel[:7].copy(), d.qacc[:7].copy(), np.zeros(7)

    def reached(self):
        """for every finished way: was the hand at its place (20 mm, 36 degrees) in the last half second, and its distance [m]"""
        n = round(HOLD / DT)
        e, t = (np.array(x[:len(x) // n * n]).reshape(-1, n)[:, -25:].mean(1) for x in (self.error, self.tilt))
        return (e < 0.02) & (t < 0.62), e

    def finish(self, t, hand, tool, world, asset, meshes):
        """load, tool point, table and pictures"""
        # not exactly at 0: MuJoCo would mark the frames as equal and ignore a centre of mass that is changed later
        hand.append(ET.fromstring(f'<body name="load" pos="0 0 {tool}"><inertial mass="1e-6" pos="1e-4 0 0" diaginertia="1e-9 1e-9 1e-9"/></body>'))
        hand.append(ET.fromstring(f'<site name="tcp" pos="0 0 {tool}" size="0.001" rgba="0 0 0 0"/>'))
        t.find("option").set("timestep", str(self.dt))
        for part, more in (("worldbody", world), ("asset", asset)):
            for x in ET.fromstring(f"<a>{more}</a>"):
                t.find(part).append(x)
        for k in t.findall("keyframe"):
            t.remove(k)
        return ET.tostring(t, encoding="unicode")

    def open(self, file, meshes):
        t = ET.parse(ROBOTS / self.folder / file).getroot()
        t.find("compiler").set("meshdir", str(ROBOTS / self.folder / "meshes"))
        if not meshes:                                # without the pictures (fast), the hulls for the contacts stay
            for b in t.iter("body"):
                for g in [g for g in b.findall("geom") if g.get("class") == "visual"]:
                    b.remove(g)
        return t


class Franka(Arm):
    folder, Kin, most = "franka", PandaKin, 2.0

    def xml(self, meshes, world, asset):
        t = self.open("panda.xml", meshes)
        a = t.find("asset")
        if not meshes:
            for x in list(a):
                if x.tag == "material" or not x.get("name"):
                    a.remove(x)
            for g in t.iter("geom"):                  # the finger hull uses a mesh of the pictures
                if g.get("mesh") == "finger_0" and a.find("mesh[@file='finger_0.obj']") is None:
                    ET.SubElement(a, "mesh", file="finger_0.obj")
        return self.finish(t, next(b for b in t.iter("body") if b.get("name") == "hand"), 0.1034, world, asset, meshes)

    def controller(self, policy):
        return Learned(self.kin, ROBOTS / f"franka/policies/{policy}.npz")

    def prepare(self):
        self.d.qpos[7:9] = 0.02                       # the fingers stay half open
        self.m.actuator_gainprm[7, 0], self.m.actuator_biasprm[7, :3] = 0, 0


class Kuka(Arm):
    """policy: normal = inverse kinematics; gentle, pain = posture search (search.py)"""
    folder, Kin, most = "kuka_iiwa14", KukaKin, 8.0
    grip = [("0 0 0.09", "0.10 0.03 0.045"), ("0.05 0 0.155", "0.012 0.012 0.03"), ("-0.05 0 0.155", "0.012 0.012 0.03")]            # simple gripper, 0.9 kg, assumed

    def xml(self, meshes, world, asset):
        t = self.open("iiwa14.xml", meshes)
        if not meshes:
            for x in t.find("asset").findall("mesh"):
                t.find("asset").remove(x)
        for j in t.iter("joint"):
            if j.get("name"):
                j.set("damping", "1"), j.set("armature", "0.1")                                                                      # as in the Panda file, assumed
        hand = next(b for b in t.iter("body") if b.get("name") == "link7")
        hand.append(ET.fromstring('<body name="gripper"><inertial mass="0.9" pos="0 0 0.10" diaginertia="0.0035 0.0015 0.0035"/>' + "".join(f'<geom type="box" pos="{x}" size="{s}" rgba="0.3 0.3 0.3 1"/>' for x, s in self.grip) + "</body>"))
        for k in (5, 6, 4):
            ET.SubElement(t.find("contact"), "exclude", body1=f"link{k}", body2="gripper")
        return self.finish(t, hand, 0.195, world, asset, meshes)

    def controller(self, policy):
        from .search import Search
        return Plain(self.kin, [10.0, 90.0, 20.0, 50.0, 3.0, 10.0, 1.0], self.most / 2) if policy == "normal" else Search(self.kin, "gentle" if policy == "gentle" else "pain", self.most / 2)

    def prepare(self):
        self.m.actuator_ctrllimited[:], self.m.actuator_forcelimited[:] = 0, 1


ARMS = dict(franka=Franka, kuka_iiwa14=Kuka)
