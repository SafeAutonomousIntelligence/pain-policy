"""Your own failure model in one class: a gearbox that loses its oil. Copy it and change the three marked places.

    python examples/your_own_failure.py            # one run of the Go1 with and one without the pain, about a minute"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import evaluate  # noqa: E402
from pain_policy.failures import FAILURES, Failure  # noqa: E402


class OilLoss(Failure):
    """The oil of one gearbox leaks out. The less oil, the faster the gear wears."""

    def setup(self, seed):                                          # 1  the state of every joint, 0 = healthy, 1 = broken
        self.oil = self.state + 1.0
        self.usual_wear = self.usual("wear")                        #    wear of the healthy robot at its usual work = 1

    def step(self, dt, s):                                          # 2  the physics: how the state grows with the load
        self.remember(dt, s)                                        #    keeps the load of the last half second for the sharp pain
        self.oil[self.joint] = max(0.0, self.oil[self.joint] - dt / 120)
        self.state += dt / 300 * s.torque ** 4 * s.speed / self.usual_wear * (1 + 20 * (1 - self.oil))
        return self.broken(self.state)                              #    number of the joint that breaks now, or None

    def dull(self):                                                 # 3  what the policy is told: how much is this joint to be spared, 0 to 0.95
        return (1 - (1 - self.state) * (0.3 + 0.7 * self.oil)).clip(0, 0.95)


FAILURES["oil"] = OilLoss

if __name__ == "__main__":
    for policy in ("gentle", "pain_1"):
        x = evaluate.one(("go1", policy, "oil", 1, 160.0))
        print(f"{policy:7s} {x['metres']:6.1f} m in {x['time']:.0f} s,", "fell" if x["fell"] else "nothing failed" if x["broke"] is None else f"joint {x['broke']} failed (the bad one is {x['joint']})")
