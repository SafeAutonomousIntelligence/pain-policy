"""Demo with sliders for all six robots: hurt a joint, watch it tire and recover, choose the pain tolerance, and see how the movement changes.

    python demo/demo.py            # then open http://localhost:8771 (only on this computer)

The pain model runs inside the simulation, 500 times per second. Fatigue moves by itself; the slider says how many times faster than in reality.
The simulation rests while nobody looks at the page."""
import argparse
import io
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import mujoco
import numpy as np
import torch
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from pain_policy import pain  # noqa: E402
from pain_policy.arms import ARMS, HOLD  # noqa: E402
from pain_policy.search import Search  # noqa: E402
from pain_policy.walkers import LOOK, WALKERS, numbers  # noqa: E402

W, H, FPS, RED = 960, 720, 30, np.array([0.80, 0.27, 0.32])
TWO = [(x, k, k + 6) for k, x in enumerate(("hip pitch", "hip roll", "hip yaw", "knee", "ankle pitch", "ankle roll"))]
DOG = [(f"{p} {x}", b + k, a + k) for p, a, b in (("front", 0, 3), ("rear", 6, 9)) for k, x in enumerate(("hip", "thigh", "knee"))]
ARM = [(x, k, None) for k, x in enumerate(("1 base", "2 shoulder", "3 upper arm", "4 elbow", "5 forearm", "6 wrist", "7 flange"))]
SHOW = {"g1": ("Unitree G1", TWO, 0.74, -118, 2.5, -7.0), "h2": ("Unitree H2", TWO, 0.95, -118, 3.4, -7.0), "go1": ("Unitree Go1", DOG, 0.2, -125, 1.3, -14.0), "anymal_c": ("ANYmal C", DOG, 0.42, -125, 2.3, -14.0),
        "franka": ("Franka Panda", ARM, 0.40, 140, 1.9, -13.0), "kuka_iiwa14": ("KUKA iiwa 14", ARM, 0.40, 140, 2.5, -13.0)}       # joints; camera: height, angle, distance, angle
KEYS, WALKS = list(SHOW), ("Pain-aware", "Gentle", "Normal")
JOINTS = [7 if SHOW[k][1] is ARM else 12 for k in KEYS]
FASTER = 30
RANGE = dict(injury=(0.0, 0.8), fatigue=(0.0, 0.6), tolerance=(0.0, 1.0), speed=(0.0, 1.0), faster=(0.0, 100.0))                  # what the policies have seen in training
SCENE = ('<geom name="table" type="plane" size="6 6 0.1" material="floor"/><light pos="0.5 -1 3" dir="0 0.3 -1" directional="true" diffuse=".55 .55 .55"/><light pos="1 1 3" dir="-0.2 -0.3 -1" directional="true" diffuse=".3 .3 .3" castshadow="false"/>'
         '<body name="goal" mocap="true"><geom type="sphere" size="0.02" contype="0" conaffinity="0" mass="0" rgba=".64 .75 .55 .9"/></body>'
         '<body name="thing" mocap="true"><geom type="cylinder" size="0.03 0.045" contype="0" conaffinity="0" mass="0" rgba=".85 .87 .91 1"/></body>')
wish = dict(robot=0, walk=0, injury=[0.0] * 12, fatigue={}, tolerance=0.0, speed=0.5, faster=float(FASTER), told=True, restart=False, kick=False, turn=[0.0, 0.0], zoom=1.0)
state, frame, fresh, lock, looked = [{}], [b"", 0], threading.Condition(), threading.Lock(), [0.0]


class Background(Search):
    """The posture search beside the simulation, so that the picture does not stop: the arm goes on with its last plan until the new one is there."""
    busy = asked = None

    def plan(self, *a):
        if self.goal is None:                                 # the very first plan: wait for it
            return Search.plan(self, *a)

        def work():
            torch.set_num_threads(1)
            self.found = Search.plan(self, *a)
        self.busy = threading.Thread(target=work, daemon=True)
        self.busy.start()
        return self.goal

    def speeds(self, q, qd, goal, goal_speed, target, felt, *more):
        if self.busy and not self.busy.is_alive():
            self.goal, self.busy = self.found, None
        if self.busy:                                         # as if place and pain had not changed since the question
            target, felt = self.asked
        else:
            self.asked = target.clone(), felt.clone()
        return super().speeds(q, qd, goal, goal_speed, target, felt, *more)


class Shown:
    """one robot with its policy, its pain and its camera"""

    def __init__(self, robot, walk):
        key = KEYS[robot]
        self.name, self.pairs, *self.view = SHOW[key]
        self.walk, self.arm, file = walk, key in ARMS, ("pain" if key == "kuka_iiwa14" else "pain_1", "gentle", "normal")[walk]
        if self.arm:
            self.r = ARMS[key](file, 11, 4000.0, meshes=True, world=SCENE, asset=LOOK)
            if isinstance(self.r.law, Search):
                self.r.law.__class__ = Background
            self.link = {self.r.m.body(f"link{k + 1}").id: k for k in range(7)}
        else:
            self.r = WALKERS[key](file)
            self.link = {b: k for k, b in enumerate(self.r.bodies)}
        self.pain, self.n = pain.OnboardPain(numbers(key), self.r.inertia, self.r.weight), len(self.r.inertia)
        self.note = "The arm touched the table or itself, it starts again" if self.arm else "The robot fell, it starts again"
        self.start(first=True)

    def start(self, first=False):
        r = self.r
        if not first:
            mujoco.mj_resetData(r.m, r.d)
            if self.arm:
                r.places = r.places.roll(-7, 0)
            r.reset()
            mujoco.mj_forward(r.m, r.d)
        self.pain.reset()
        self.v, self.gone, self.shown, self.fell, self.at, self.reached, self.ways = 0.0, 0.0, np.zeros((3, self.n)), False, None, 0, 0

    def value(self):
        return f"{self.reached} of {self.ways} targets reached" if self.arm else f"{abs(self.v):.2f} m/s"

    def kick(self):
        if not self.arm:
            a = np.random.uniform(0, 2 * np.pi)
            self.r.kick(0.35 * np.array([np.cos(a), np.sin(a)]))

    def step(self, w):
        r, p = self.r, self.pain
        dt = r.m.opt.timestep
        p.injury[:] = w["injury"]
        r.felt[:] = pain.signal(p.dull(), p.sharp(), w["tolerance"]) if w["told"] and self.walk == 0 else 0
        if self.arm:
            hit = r.step()
            i, long, hand = (r.count - 1) // round(HOLD / dt), round(HOLD / dt), r.d.site("tcp")
            if r.count % long == 0:
                self.reached, self.ways = int(r.reached()[0].sum()), i + 1
            (goal, thing), q = (r.m.body(x).mocapid[0] for x in ("goal", "thing")), np.zeros(4)
            r.d.mocap_pos[goal], r.d.mocap_pos[thing] = r.places[i].numpy(), hand.xpos if i % 2 else [0, 0, -1]
            mujoco.mju_mat2Quat(q, hand.xmat)
            r.d.mocap_quat[thing] = q
            self.fell = bool(self.fell or hit)
        else:
            self.gone += np.clip(w["speed"] - self.gone, -0.35 * dt, 0.35 * dt)
            on = self.gone > .05
            r.command[:] = [self.gone, np.clip(-r.place()[1], -.2, .2) * on, np.clip(-1.5 * r.yaw(), -.5, .5) * on]
            r.move()
            self.v += dt / 1.6 * (r.d.qvel[r.v0] - self.v)
            self.fell = bool(self.fell or r.fallen())
        p.step(dt, *r.motors(), faster=w["faster"])
        np.clip(p.fatigue, 0, RANGE["fatigue"][1], out=p.fatigue)
        dull, sharp = p.dull(), p.sharp()
        self.shown += min(1.0, dt) * (np.stack([0.2 * dull, sharp, 1 - (1 - 0.2 * dull) * (1 - sharp)]) - self.shown)              # mean of about one second; dull pain alone is drawn weaker

    def look(self, cam):
        high, cam.azimuth, _, _ = self.view
        p = np.array([0.25, 0.0, high]) if self.arm else np.array([*self.r.place()[:2], high])
        self.at = p if self.at is None else self.at + 0.12 * (p - self.at)
        cam.lookat[:] = self.at


def simulate():
    """Runs in the main thread (the picture needs it), in real time."""
    torch.set_num_threads(1)
    have, r, renderer, falls = None, None, None, 0
    while True:
        new = wish["robot"], wish["walk"]
        if new != have:
            state[0] = dict(robot=new[0], walk=new[1], loading=True)
            if renderer:
                renderer.close()
            before, had, have, falls = r, have, new, 0
            r = Shown(*have)
            if before and had[0] == have[0]:
                r.pain.fatigue[:] = before.pain.fatigue       # another policy, the same tired robot
            m = r.r.m
            m.vis.global_.offwidth, m.vis.global_.offheight, m.vis.quality.offsamples = W, H, 4
            renderer, cam = mujoco.Renderer(m, H, W), mujoco.MjvCamera()
        else:
            r.start()
        wish["restart"] = wish["kick"] = False
        m, d, dt = r.r.m, r.r.d, r.r.m.opt.timestep
        k, t0, down = 0, time.perf_counter(), None
        while not wish["restart"] and (wish["robot"], wish["walk"]) == have:
            if time.time() - looked[0] > 4:                   # nobody looks: rest
                time.sleep(0.1)
                t0 = time.perf_counter() - k * dt
                continue
            with lock:
                w = json.loads(json.dumps(wish))
                wish["kick"], wish["fatigue"] = False, {}
            if (w["robot"], w["walk"]) != have:               # changed this very moment
                continue
            for j, v in w["fatigue"].items():
                r.pain.fatigue[int(j)] = v
            if w["kick"]:
                r.kick()
            for _ in range(round(1 / FPS / dt)):
                r.step(w)
                k += 1
            if down is None and r.fell:
                down, falls = k * dt, falls + 1
            state[0] = dict(robot=have[0], walk=have[1], t=round(k * dt, 2), dull=r.shown[0].round(3).tolist(), sharp=r.shown[1].round(3).tolist(), pain=r.shown[2].round(3).tolist(), value=r.value(), note=r.note if r.fell else "", falls=falls,
                            **{x: w[x] for x in ("injury", "tolerance", "told", "faster")}, fatigue=r.pain.fatigue.round(3).tolist(), want=w["speed"])
            if down is not None and k * dt > down + 2:
                break
            r.look(cam)
            cam.azimuth += w["turn"][0]
            cam.elevation, cam.distance = float(np.clip(r.view[3] + w["turn"][1], -80, 5)), r.view[2] * w["zoom"]
            if not r.arm:
                d.light_xpos[:, :2] = m.light_pos[:, :2] + r.r.place()[:2]                                # the shadow stays with the robot
            renderer.update_scene(d, cam)
            for g in renderer.scene.geoms[:renderer.scene.ngeom]:                                         # the more it hurts, the redder
                j = r.link.get(int(m.geom_bodyid[g.objid])) if g.objtype == mujoco.mjtObj.mjOBJ_GEOM and g.objid >= 0 else None
                if j is not None:
                    g.rgba[:3] = g.rgba[:3] * (1 - r.shown[2][j]) + RED * r.shown[2][j]
            b = io.BytesIO()
            Image.fromarray(renderer.render()).save(b, "JPEG", quality=84)
            with fresh:
                frame[:] = b.getvalue(), frame[1] + 1
                fresh.notify_all()
            late = t0 + k * dt - time.perf_counter()
            if late > 0:
                time.sleep(late)
            elif late < -0.5:                                 # computer busy: slower than real time, no jumps
                t0 -= late


def order(x):
    """Checks one message of the page and turns it into wishes."""
    with lock:
        if "robot" in x:                                      # another robot: healthy, with pain
            if not 0 <= int(x["robot"]) < len(KEYS):
                raise ValueError("robot")
            wish.update(robot=int(x["robot"]), walk=0, injury=[0.0] * JOINTS[int(x["robot"])], fatigue={}, turn=[0.0, 0.0], zoom=1.0)
        if "walk" in x:
            if not 0 <= int(x["walk"]) < 3:
                raise ValueError("walk")
            wish["walk"] = int(x["walk"])
        n = JOINTS[wish["robot"]]
        if "fatigue" in x:                                    # only the joints whose slider was moved
            a, b = RANGE["fatigue"]
            v = {int(j): min(b, max(a, float(q))) for j, q in x["fatigue"].items()}
            if any(not 0 <= j < n or q != q for j, q in v.items()):
                raise ValueError("fatigue")
            wish["fatigue"] = {**wish["fatigue"], **v}
        for k, (a, b) in RANGE.items():
            if k in x and k != "fatigue":
                v = [min(b, max(a, float(q))) for q in (x[k] if k == "injury" else [x[k]])]
                if any(q != q for q in v) or len(v) != (n if k == "injury" else 1):
                    raise ValueError(k)
                wish[k] = v if k == "injury" else v[0]
        if "told" in x:
            wish["told"] = bool(x["told"])
        if "turn" in x:
            wish["turn"] = [float(np.clip(wish["turn"][0] - 0.35 * float(x["turn"][0]), -3600, 3600)), float(np.clip(wish["turn"][1] - 0.25 * float(x["turn"][1]), -80, 20))]
        if "zoom" in x:
            wish["zoom"] = float(np.clip(wish["zoom"] * float(x["zoom"]), 0.4, 2.5))
        if x.get("home"):
            wish.update(turn=[0.0, 0.0], zoom=1.0)
        for k in ("restart", "kick"):
            wish[k] = wish[k] or bool(x.get(k))


class Page(BaseHTTPRequestHandler):
    protocol_version, timeout = "HTTP/1.1", 30

    def handle(self):
        try:
            super().handle()
        except OSError:                                       # the page was closed
            pass

    def log_message(self, *a):
        pass

    def reply(self, body, kind="application/json", code=200):
        body = body if isinstance(body, bytes) else body.encode()
        self.send_response(code)
        for a, b in (("Content-Type", kind), ("Content-Length", str(len(body))), ("Cache-Control", "no-store")):
            self.send_header(a, b)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/":
            return self.reply((HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
        if self.path == "/about":
            return self.reply(json.dumps(dict(robots=[dict(name=SHOW[k][0], walks=WALKS, arm=SHOW[k][1] is ARM, joints=SHOW[k][1]) for k in KEYS], range=RANGE, faster=FASTER)))
        if self.path == "/state":
            return self.reply(json.dumps(state[0]))
        if self.path.startswith("/frame"):                    # one complete picture, as soon as there is a new one
            looked[0] = time.time()
            with fresh:
                n = frame[1]
                fresh.wait_for(lambda: frame[1] != n and frame[0], 2.0)
                x = frame[0]
            return self.reply(x, "image/jpeg") if x else self.reply("not yet", "text/plain", 503)
        self.reply("not found", "text/plain", 404)

    def do_POST(self):
        try:
            order(json.loads(self.rfile.read(min(3000, int(self.headers.get("Content-Length") or 0))) or "{}"))
        except (ValueError, TypeError, AttributeError, KeyError, IndexError) as e:
            return self.reply(json.dumps(dict(error=str(e))), code=400)
        self.reply("{}")


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--port", type=int, default=8771)
    a = a.parse_args()
    server = ThreadingHTTPServer(("127.0.0.1", a.port), Page)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"http://localhost:{a.port}", flush=True)
    try:
        simulate()
    except KeyboardInterrupt:
        pass
