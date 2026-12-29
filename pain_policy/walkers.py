"""Four walking robots in MuJoCo: Unitree G1, H2 and Go1, ANYmal C. Policies from reinforcement learning, 50 Hz, 12 leg joints.

    w = Go1("pain_1", seed=0)             # robots/go1/policies/pain_1.npz
    w.felt[:] = pain.signal(dull, sharp)  # 24 numbers; stays 0 for the policies that feel nothing
    w.step(speed=0.5)                     # one physics step of 2 ms, straight on"""
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

ROBOTS = Path(__file__).resolve().parent.parent / "robots"
LOOK = ('<texture name="ground" type="2d" builtin="checker" rgb1=".27 .31 .38" rgb2=".23 .26 .32" width="512" height="512"/><texture type="skybox" builtin="gradient" rgb1=".18 .204 .251" rgb2=".18 .204 .251" width="32" height="32"/>'
        '<material name="floor" texture="ground" texrepeat="4 4" texuniform="true"/>')
VIEW = ('<visual><global offwidth="1920" offheight="1080"/><headlight ambient=".45 .45 .45" diffuse=".5 .5 .5" specular=".1 .1 .1"/><rgba haze=".18 .204 .251 1"/></visual>')
FLOOR = '<light pos="0 -1 4" dir="0 .2 -1" directional="true" diffuse=".6 .6 .6"/><geom name="floor" type="plane" size="0 0 .05" material="floor"/>'
TWO_LEGS = [f"{s}_{k}_joint" for s in ("left", "right") for k in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")]
FOUR_LEGS = [f"{leg}_{j}_joint" for leg in ("FR", "FL", "RR", "RL") for j in ("hip", "thigh", "calf")]


def numbers(name):
    """usual loads of the healthy robot, measured in its normal walk"""
    return json.loads((ROBOTS / name / "numbers.json").read_text())


class Walker:
    folder = base = None
    joints, share = TWO_LEGS, 1.0                       # share of the weight that one leg usually carries
    acceleration, kick_size, clock = 0.35, 0.5, 0.8     # m/s^2; m/s; s, period of the step clock (None: free gait)
    dt = 0.002

    def __init__(self, policy="pain_1", seed=0):
        import torch

        from .net import Net
        self.torch, rng = torch, np.random.default_rng(seed)
        self.m = m = mujoco.MjModel.from_xml_string(self.xml())
        self.extra_load(rng)
        self.d = d = mujoco.MjData(m)
        mujoco.mj_setConst(m, d)
        self.net = Net(ROBOTS / self.folder / f"policies/{policy}.npz")
        self.feels = (self.net.mean.shape[-1] - 25) % (47 if self.clock else 45) == 0      # a history of observations and 25 numbers for the pain; the normal walks have 12 other inputs, always 1
        free, motor = int(m.body_jntadr[m.body(self.base).id]), {int(m.actuator_trnid[a, 0]): a for a in range(m.nu)}
        self.q0, self.v0 = int(m.jnt_qposadr[free]), int(m.jnt_dofadr[free])

        def places(names):
            j = np.array([m.joint(n).id for n in names])
            return m.jnt_qposadr[j].astype(int), m.jnt_dofadr[j].astype(int), np.array([motor[i] for i in j])
        self.q, self.v, self.a = places(self.joints)
        self.upper = self.upper_joints()
        if self.upper:
            self.uq, self.uv, self.ua = places(list(self.upper))
            self.u_goal, self.u_kp, self.u_kd, self.u_limit = np.array(list(self.upper.values())).T
        self.bodies = [int(m.jnt_bodyid[m.joint(n).id]) for n in self.joints]
        self.limit, self.felt, self.command = self.torque.copy(), np.zeros(24), np.zeros(3)
        self.inertia, self.damping, self.weight = m.dof_armature[self.v].copy(), m.dof_damping[self.v].copy(), float(m.body_mass.sum() * 9.81 * self.share)
        self.reset()
        m.geom_friction[self.feet() + [m.geom("floor").id], 0] = rng.uniform(0.6, 1.0)
        self.start_noise(rng)
        self.rng = rng

    # ---- robot by robot
    def xml(self):
        raise NotImplementedError

    def upper_joints(self):
        """name -> (angle, kp, kd, highest torque) of the joints that the policy does not move"""
        return {}

    def feet(self):
        raise NotImplementedError

    def extra_load(self, rng):
        raise NotImplementedError

    def fallen(self):
        return bool(self.d.qpos[self.q0 + 2] < self.low[0] or self.upright() < self.low[1])

    # ---- the same for all
    def reset(self):
        self.action, self.goal, self.count, self.phase = np.zeros(12), self.pose.copy(), 0, 0.0
        self.net.reset()                                 # the network remembers its last five observations
        self.d.qpos[self.q0:self.q0 + 7] = [0, 0, self.height, 1, 0, 0, 0]
        self.d.qpos[self.q] = self.pose
        if self.upper:
            self.d.qpos[self.uq] = self.u_goal

    def start_noise(self, rng):
        self.d.qpos[self.q] += rng.uniform(-0.03, 0.03, 12)

    def place(self):
        return self.d.qpos[self.q0:self.q0 + 3]

    def yaw(self):
        w, x, y, z = self.d.qpos[self.q0 + 3:self.q0 + 7]
        return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))

    def down(self):
        w, x, y, z = self.d.qpos[self.q0 + 3:self.q0 + 7]
        return -np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])

    def upright(self):
        return float(-self.down()[2])

    def observe(self):
        d = self.d
        o = [d.qvel[self.v0 + 3:self.v0 + 6] * 0.25, self.down(), self.command * [2.0, 2.0, 0.25], d.qpos[self.q] - self.pose, d.qvel[self.v] * 0.05, self.action]
        if self.clock:
            t = 2 * np.pi * (self.count * self.dt + self.phase) / self.clock
            o.append([np.sin(t), np.cos(t)])
        return np.concatenate(o)

    def think(self):
        """one step of the policy: 45 or 47 observations and the pain -> goal angles of the legs"""
        x = np.concatenate([self.observe(), np.append(self.felt, 0.0) if self.feels else np.ones(12)]).astype(np.float32)
        with self.torch.inference_mode():
            self.action = self.net(self.torch.from_numpy(x)[None])[0].numpy().astype(float)
        self.goal = self.pose + self.scale * self.action

    def follow(self, speed, t):
        """straight on: slowly up to the ordered speed, back to the line"""
        self.command[:] = [min(speed, self.acceleration * t), np.clip(-self.d.qpos[self.q0 + 1], -.2, .2), np.clip(-1.5 * self.yaw(), -.5, .5)]

    def move(self):
        """one physics step with the present command"""
        m, d = self.m, self.d
        if self.count % 10 == 0:
            self.think()
        d.ctrl[self.a] = np.clip(self.kp * (self.goal - d.qpos[self.q]) - self.kd * d.qvel[self.v], -self.limit, self.limit)
        if self.upper:
            d.ctrl[self.ua] = np.clip(self.u_kp * (self.u_goal - d.qpos[self.uq]) - self.u_kd * d.qvel[self.uv], -self.u_limit, self.u_limit)
        self.count += 1
        mujoco.mj_step(m, d)

    def step(self, speed, t=None):
        self.follow(speed, self.d.time if t is None else t)
        self.move()

    def kick(self, push):
        self.d.qvel[self.v0:self.v0 + 2] += push

    def motors(self, forces=True):
        """torque, speed, acceleration of every leg joint and the force through it"""
        d = self.d
        if forces:
            mujoco.mj_rnePostConstraint(self.m, d)
        return d.qfrc_actuator[self.v].copy(), d.qvel[self.v].copy(), d.qacc[self.v].copy(), np.linalg.norm(d.cfrc_int[self.bodies, 3:], axis=1) if forces else np.zeros(12)


class Go1(Walker):
    folder, base, joints, share, acceleration, clock = "go1", "trunk", FOUR_LEGS, 0.5, 0.5, None          # a trotting dog stands on two legs
    height, low, weak = 0.29, (0.14, 0.5), [1, 4, 7, 10, 2, 5, 8, 11]                                       # weak joints of the test: the thighs and calves
    _i, _w = np.array([0.000111842 * 36, 0.000111842 * 36, 0.000111842 * 81]), 2 * np.pi * 10             # gains of mjlab: 10 Hz, damping ratio 2
    kp, kd = np.tile(_i * _w ** 2, 4), np.tile(4 * _i * _w, 4)
    torque = np.array([23.7, 23.7, 35.55] * 4)
    pose = np.array([0.1, 0.9, -1.8, -0.1, 0.9, -1.8] * 2)
    scale, load = 0.25 * torque / kp, 0.5

    def xml(self):
        f = ROBOTS / self.folder
        x = re.sub(r'meshdir="[^"]*"', f'meshdir="{f / "meshes"}"', (f / f"{self.folder}.xml").read_text(), count=1)
        x = re.sub(r'(<material name="dark" rgba=)"[^"]*"', r'\1"0.72 0.76 0.83 1"', x) if self.folder == "go1" else x
        x = x.replace("</asset>", LOOK + "</asset>", 1).replace("</worldbody>", FLOOR + "</worldbody>", 1)
        return x.replace("<worldbody>", f'<option timestep="{self.dt}" integrator="implicitfast"/>{VIEW}<worldbody>', 1)

    def extra_load(self, rng):
        self.m.body_mass[self.m.body("trunk").id] += rng.uniform(0, self.load)

    def feet(self):
        return [g for g in range(self.m.ngeom) if self.m.geom(g).name.endswith("_foot_collision")]


class Anymal(Go1):
    folder, height, low, load = "anymal_c", 0.57, (0.28, 0.5), 2.0
    kp, kd, torque = np.full(12, 80.0), np.full(12, 2.0), np.full(12, 80.0)                               # gains: ours; limit: MuJoCo Menagerie
    pose = np.array([0, 0.5, -0.8, 0, 0.5, -0.8, 0, -0.5, 0.8, 0, -0.5, 0.8])
    scale = 0.25 * torque / kp


class H2(Walker):
    """Locked: waist roll and pitch, wrists, head. Gains, limits and pose from Unitree's own H2 walking task."""
    folder, base, height, low, weak = "h2", "pelvis", 1.03, (0.65, 0.7), [3, 7, 4, 9, 1, 10]                 # weak: knee, hip roll, ankle pitch
    kp, kd = np.array([200., 200, 200, 200, 40, 40] * 2), np.array([4., 4, 4, 4, 2, 2] * 2)
    torque = np.array([360., 360, 360, 360, 66, 19] * 2)
    pose = np.array([-0.25, 0, 0, 0.5, -0.25, 0] * 2)
    scale = 0.25 * torque / kp
    locked = ("waist_roll", "waist_pitch", "wrist", "head")
    # not in h2_mujoco.xml (MuJoCo would guess it from the shape): value of Unitree's own training file and URDF
    pelvis = dict(pos="0.00027091 -3.31e-05 -0.0145255", quat="0.707868 0.706283 -0.00931318 0.0010183", mass="8.5477", diaginertia="0.0352772 0.0272349 0.0226885")

    def xml(self):
        r = ET.parse(ROBOTS / "h2/h2_mujoco.xml").getroot()
        r.find("compiler").set("meshdir", str(ROBOTS / "h2/meshes"))
        r.find("option").set("timestep", str(self.dt)), r.find("option").set("integrator", "implicitfast")
        out = lambda n: any(x in n for x in self.locked)  # noqa: E731
        for b in r.iter("body"):
            for j in [j for j in b.findall("joint") if out(j.get("name", ""))]:
                b.remove(j)
        next(b for b in r.iter("body") if b.get("name") == "pelvis").insert(0, ET.Element("inertial", self.pelvis))
        for tag in ("actuator", "sensor"):
            s = r.find(tag)
            for e in list(s) if s is not None else []:
                if tag == "sensor" or out(e.get("joint", "")):
                    s.remove(e)
        w = r.find("worldbody")
        for e in [e for e in w if e.tag != "body"]:
            w.remove(e)
        x = ET.tostring(r, encoding="unicode").replace("</asset>", LOOK + "</asset>", 1)
        return x.replace("<worldbody>", f"{VIEW}<worldbody>{FLOOR}", 1)

    def upper_joints(self):
        arms = {f"{s}_{k}_joint": (v * (-1 if s == "right" and k == "shoulder_roll" else 1), 40.0, 2.0, 54.0) for s in ("left", "right")
                for k, v in (("shoulder_pitch", 0.35), ("shoulder_roll", 0.18), ("shoulder_yaw", 0.0), ("elbow", 0.87))}
        return {"waist_yaw_joint": (0.0, 150.0, 3.0, 120.0), **arms}

    def extra_load(self, rng):
        self.m.body_mass[self.m.body("torso_link").id] += rng.uniform(0, 1.0)

    def feet(self):
        under = [self.m.body(f"{s}_ankle_pitch_link").id for s in ("left", "right")]
        return [g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] in under]

    def start_noise(self, rng):
        self.phase = rng.uniform(0, 0.8)
        super().start_noise(rng)


class G1(Walker):
    """29 joints; waist roll and pitch locked. Gains and pose as in Unitree's unitree_rl_gym. The policy runs after the physics step."""
    folder, base, height, low, weak = "g1", "pelvis", None, (0.5, 0.7), [0, 6, 1, 7, 3, 9, 4, 10]             # weak: hip pitch, hip roll, knee, ankle pitch
    kp, kd = np.array([100, 100, 100, 150, 40, 40] * 2, dtype=np.float32), np.array([2, 2, 2, 4, 2, 2] * 2, dtype=np.float32)
    torque = np.full(12, np.inf)                                                                          # the limits of the robot file count
    pose = np.array([-0.1, 0.0, 0.0, 0.3, -0.2, 0.0] * 2, dtype=np.float32)
    scale, locked = 0.25, ("waist_roll_joint", "waist_pitch_joint")

    def xml(self):
        r = ET.parse(ROBOTS / "g1/g1_29dof.xml").getroot()
        r.find("compiler").set("meshdir", str(ROBOTS / "g1/meshes"))
        for b in r.iter("body"):
            for j in [j for j in b.findall("joint") if j.get("name") in self.locked]:
                b.remove(j)
        for tag in ("actuator", "sensor"):
            s = r.find(tag)
            for e in list(s) if s is not None else []:
                if e.get("joint") in self.locked:
                    s.remove(e)
        option = r.find("option")
        if option is None:
            option = ET.Element("option")
            r.insert(1, option)
        option.set("timestep", str(self.dt))
        x = ET.tostring(r, encoding="unicode").replace("</asset>", LOOK + "</asset>", 1).replace("</worldbody>", FLOOR + "</worldbody>", 1)
        return x.replace("<worldbody>", f"{VIEW}<worldbody>", 1)

    def upper_joints(self):
        arm = (("shoulder_pitch", 60.0, 2.0), ("shoulder_roll", 60.0, 2.0), ("shoulder_yaw", 60.0, 2.0), ("elbow", 40.0, 1.5), ("wrist_roll", 20.0, 1.0))
        wrist = (("wrist_pitch", 20.0, 1.0), ("wrist_yaw", 20.0, 1.0))
        return {"waist_yaw_joint": (0.0, 200.0, 5.0, np.inf), **{f"{s}_{k}_joint": (0.0, kp, kd, np.inf) for part in (arm, wrist) for s in ("left", "right") for k, kp, kd in part}}

    def extra_load(self, rng):
        self.m.body_mass[self.m.body(("left" if rng.random() < 0.5 else "right") + "_wrist_yaw_link").id] += rng.uniform(0, 0.5)

    def feet(self):
        under = [self.m.body(f"{s}_ankle_roll_link").id for s in ("left", "right")]
        return [g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] in under]

    def reset(self):
        self.action, self.goal, self.count = np.zeros(12, dtype=np.float32), self.pose.copy(), 0
        self.net.reset()
        self.d.qpos[self.q], self.d.qpos[self.uq] = self.pose, self.u_goal
        self.low_limit, self.high_limit = self.m.actuator_ctrlrange.T.copy()
        self.limited = self.m.actuator_ctrllimited.astype(bool)

    def start_noise(self, rng):
        self.d.time = rng.uniform(0, 0.8)
        super().start_noise(rng)
        mujoco.mj_forward(self.m, self.d)

    def think(self):
        o, phase = np.zeros(47, dtype=np.float32), (self.d.time % 0.8) / 0.8
        w, x, y, z = self.d.qpos[self.q0 + 3:self.q0 + 7]
        o[:3] = self.d.qvel[self.v0 + 3:self.v0 + 6] * 0.25
        o[3:6] = [2 * (-z * x + w * y), -2 * (z * y + w * x), 1 - 2 * (w * w + z * z)]
        o[6:9] = self.command * np.array([2.0, 2.0, 0.25])
        o[9:21] = self.d.qpos[self.q] - self.pose
        o[21:33] = self.d.qvel[self.v] * 0.05
        o[33:45] = self.action
        o[45:47] = [np.sin(2 * np.pi * phase), np.cos(2 * np.pi * phase)]
        more = np.append(self.felt, 0.0).astype(np.float32) if self.feels else np.ones(12, dtype=np.float32)
        with self.torch.inference_mode():
            self.action = self.net(self.torch.cat([self.torch.from_numpy(o)[None], self.torch.from_numpy(more)[None]], 1)).numpy().reshape(12)
        self.goal = self.action * self.scale + self.pose

    def move(self):
        d = self.d
        d.ctrl[self.a] = (self.goal - d.qpos[self.q]) * self.kp - d.qvel[self.v] * self.kd
        d.ctrl[self.ua] = (self.u_goal - d.qpos[self.uq]) * self.u_kp - d.qvel[self.uv] * self.u_kd + d.qfrc_bias[self.uv]
        d.ctrl[:] = np.where(self.limited, np.clip(d.ctrl, self.low_limit, self.high_limit), d.ctrl)
        d.ctrl[self.a] = np.clip(d.ctrl[self.a], -self.limit, self.limit)
        mujoco.mj_step(self.m, d)
        self.count += 1
        if self.count % 10 == 0:
            self.think()


WALKERS = dict(g1=G1, h2=H2, go1=Go1, anymal_c=Anymal)
