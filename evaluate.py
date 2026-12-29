"""The test: how far does a robot get until its first joint fails?

One joint is weak from the start and a failure model decides what happens to it (pain_policy/failures.py). The walkers walk straight on at an
ordered speed and get kicks, the arms move their hand to a new place every 4 s. A run ends when the first joint fails (any joint), when the
robot falls or the arm touches the table or itself, at the latest after 320 s.

    python evaluate.py go1                                   all 960 runs of one robot -> results/new/go1.jsonl   (hours on a laptop)
    python evaluate.py go1 --policy gentle pain_1 --failure wear heat --case 0 1 2 --workers 4
    python evaluate.py go1 --check 6                         repeats 6 stored runs of results/raw and compares them

Policies: normal, gentle (both are told nothing), pain_1, pain_2, pain_3 (three trainings). KUKA: normal, gentle, pain, untold (the search without the pain)."""
import argparse
import json
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from pain_policy import pain
from pain_policy.arms import ARMS
from pain_policy.failures import FAILURES, Signals
from pain_policy.walkers import WALKERS, numbers

HERE = Path(__file__).resolve().parent
ROBOTS = [*WALKERS, *ARMS]
WARM, LONG, CASES = 4.0, 320.0, 24                    # s to start walking, s, cases per policy and failure model
ENOUGH = 1 / 1.2                                      # mission success: at least this share of the ordered distance (or places)


def policies(robot):
    return ("normal", "gentle", "untold", "pain") if robot == "kuka_iiwa14" else ("normal", "gentle", "pain_1", "pain_2", "pain_3")


def case(robot, i):
    """weak joint, ordered speed, random seed; the same for every policy and failure model"""
    R = WALKERS[robot]
    r = np.random.default_rng([1 if robot == "g1" else 11, 1000 + i])
    if robot == "g1":
        r.integers(2, 4), r.uniform()                 # two numbers of an earlier test that are not used any more
    return R.weak[i % len(R.weak)], float(r.uniform(0.3, 0.7)), 6000 + i


class Meter:
    """turns the motor signals of one time step into what the failure models use"""

    def __init__(self, N, robot, rate):
        self.N, self.inertia, self.zero = {k: np.array(v) for k, v in N.items() if k != "wear"}, robot.inertia, np.zeros(len(robot.inertia))
        self.rate = pain.LoadRate(N, robot.inertia, robot.weight) if rate else None

    def step(self, dt, torque, speed, acceleration, force):
        r = self.rate.step(dt, torque, speed, acceleration, force) if self.rate else self.zero
        gear = np.abs(torque - self.inertia * acceleration)                        # torque that passes through the gearbox
        return Signals(r, gear / self.N["gear"], np.abs(speed) / self.N["speed"], (torque / self.N["rms"]) ** 2, gear)


def apply(failure, robot, joint):
    """what the failure does to the robot"""
    s = failure.strength()
    if s is not None:
        robot.limit[joint] = s
    if failure.stuck.any() or robot.sticks:
        robot.sticks = True
        robot.m.dof_damping[robot.v] = np.where(failure.stuck > 0, 50.0, robot.damping)


def walk(robot, policy, failure, i, seconds=LONG):
    joint, speed, seed = case(robot, i)
    N, w = numbers(robot), WALKERS[robot](policy, seed)
    w.sticks = False
    when = [WARM + 20 * q + w.rng.uniform(3, 17) for q in range(int(seconds // 20))]                      # one kick every 20 s
    kicks = list(zip(when, w.rng.uniform(-w.kick_size, w.kick_size, (len(when), 2))))
    told, dt = policy.startswith("pain"), w.m.opt.timestep
    F = FAILURES[failure](N, joint, i, told)
    M, warm, n, broke, fell, path = Meter(N, w, F.uses_rate), round(WARM / dt), 0, None, None, []
    for q in range(warm + round(seconds / dt)):
        t = q * dt
        w.follow(speed, t)
        if kicks and t >= kicks[0][0]:
            w.kick(kicks.pop(0)[1])
        if q % 10 == 0 and told:
            w.felt[:] = pain.signal(F.dull(), F.sharp())
        w.move()
        x = w.motors(F.uses_rate)
        if w.fallen():
            fell = t - WARM
            break
        if q < warm:
            if F.uses_rate:
                M.step(dt, *x)
            continue
        if (q - warm) % 50 == 0:
            path.append(w.place()[:2].tolist())       # every 0.1 s
        broke = F.step(dt, M.step(dt, *x))
        n += 1
        apply(F, w, joint)
        if broke is not None:
            break
    time, p = max(n, 1) * dt, np.array(path).reshape(-1, 2)
    metres = float(w.place()[0] - p[0, 0]) if len(p) else 0.0
    v = np.diff(p[::8], axis=0) / 0.8
    return dict(joint=joint, broke=broke, fell=fell is not None, time=time, metres=metres, ordered=speed,
                success=bool(len(p) > 800 and p[800, 0] - p[0, 0] >= speed * 80 * ENOUGH and time > 80), error=float(np.hypot(v[:, 0] - speed, v[:, 1]).mean()) if len(v) else None)


def reach(robot, policy, failure, i, seconds=LONG):
    R = ARMS[robot]
    joint, N = R.weak[i % len(R.weak)], numbers(robot)
    a = R(policy, 1000 + i, WARM + seconds)           # the first way is the warm-up
    a.sticks = False
    # a healthy joint bears the same share of its strength as the most loaded joint
    top = {k: (np.array(x) / a.torque).max() * a.torque if k == "peak" else np.full(7, max(x)) for k, x in N["wear"].items()}
    N["wear"] = {k: np.where(np.arange(7) == joint, x, top[k]) for k, x in N["wear"].items()}
    told, dt = policy.startswith("pain"), a.dt
    F = FAILURES[failure](N, joint, i, told)
    M, warm, n, broke, touched = Meter(N, a, F.uses_rate), round(WARM / dt), 0, None, False
    for q in range(warm + round(seconds / dt)):
        if q % 10 == 0 and told:
            a.felt[:] = pain.signal(F.dull(), F.sharp())
        touch = a.step()
        if q < warm:
            if F.uses_rate:
                M.step(dt, *a.motors())
            continue
        if touch:
            touched = True
            break
        broke = F.step(dt, M.step(dt, *a.motors()))
        n += 1
        apply(F, a, joint)
        if broke is not None:
            break
    held, e = (x[1:] for x in a.reached())
    ways = np.linalg.norm(np.diff(a.places.numpy(), axis=0), axis=1)[:len(held)]                          # straight distances; a way counts if its place was reached
    time = max(n, 1) * dt
    return dict(joint=joint, broke=broke, fell=touched, time=time, metres=float((ways * held).sum()), ordered=None, success=bool(time > 79.9 and held[:20].sum() >= 20 * ENOUGH),
                error=float(e.mean()) if len(e) else None, reached=int(held.sum()), ways=len(held))


def one(job):
    import torch
    torch.set_num_threads(1)
    robot, policy, failure, i, seconds = job
    return dict(robot=robot, policy=policy, failure=failure, case=i, **(walk if robot in WALKERS else reach)(robot, policy, failure, i, seconds))


def check(robot, k, workers):
    """k stored runs again, spread over failure models and policies, short ones first"""
    old = [json.loads(x) for x in (HERE / f"results/raw/{robot}.jsonl").read_text().splitlines()]
    pick, names = [], list(FAILURES)
    for n in range(k):
        q = sorted((x for x in old if x["failure"] == names[n % 8] and x["policy"] == policies(robot)[-1 - n % 4] and x["time"] > 15), key=lambda x: x["time"])
        pick.append(q[n // 8])
    bad = 0
    with get_context("spawn").Pool(workers) as p:
        for x, y in zip(pick, p.imap(one, [(robot, x["policy"], x["failure"], x["case"], LONG) for x in pick])):
            same = x["broke"] == y["broke"] and x["fell"] == y["fell"] and abs(x["time"] - y["time"]) < 1e-6 and abs(x["metres"] - y["metres"]) < 1e-6
            bad += not same
            print("same     " if same else "DIFFERENT", robot, x["failure"], x["policy"], "case", x["case"], f"  stored {x['time']:.3f} s {x['metres']:.6f} m   now {y['time']:.3f} s {y['metres']:.6f} m", flush=True)
    print(f"{k - bad} of {k} runs are the same. Other processors or library versions round differently, then single runs differ and only the means can be compared." if bad else f"all {k} runs are the same")


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("robot", choices=ROBOTS)
    a.add_argument("--policy", nargs="+")
    a.add_argument("--failure", nargs="+", choices=list(FAILURES), default=list(FAILURES))
    a.add_argument("--case", nargs="+", type=int, default=list(range(CASES)))
    a.add_argument("--seconds", type=float, default=LONG)
    a.add_argument("--workers", type=int, default=4)
    a.add_argument("--out", type=Path)
    a.add_argument("--check", type=int, metavar="K")
    a = a.parse_args()
    if a.check:
        return check(a.robot, a.check, a.workers)
    out = a.out or HERE / f"results/new/{a.robot}.jsonl"
    out.parent.mkdir(parents=True, exist_ok=True)
    have = {(x["policy"], x["failure"], x["case"]) for x in map(json.loads, out.read_text().splitlines())} if out.exists() else set()         # goes on where it stopped
    jobs = [(a.robot, p, f, i, a.seconds) for i in a.case for f in a.failure for p in a.policy or policies(a.robot) if (p, f, i) not in have]
    with get_context("spawn").Pool(a.workers) as p, open(out, "a") as f:
        for n, x in enumerate(p.imap_unordered(one, jobs), 1):
            f.write(json.dumps(x) + "\n")
            f.flush()
            end = "fell or touched" if x["fell"] else "still working" if x["broke"] is None else f"joint {x['broke']} failed"
            print(f"{n}/{len(jobs)}  {x['policy']:7s} {x['failure']:10s} case {x['case']:2d}  {x['metres']:6.1f} m  {x['time']:5.1f} s  {end}", flush=True)
    print("->", out)


if __name__ == "__main__":
    main()
