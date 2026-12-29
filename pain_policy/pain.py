"""The pain interface. This file is all that a failure model and a robot policy have to share.

A failure model knows two things about every joint:

    dull   0 to 1    share of the joint's reserve that is gone (0 = healthy). Message: "This joint is weak, protect it." It lasts, even at rest.
    load   0 and up  how hard the joint works now, 1 = the highest load a healthy joint should see

From these two numbers comes the second pain:

    sharp  0 to 1    message: "This movement harms the joint, stop it." It comes with the load, sooner if the joint is weak, and goes with it.

The policy gets  signal(dull, sharp, tolerance): two numbers per joint, nothing else about the failure."""
import numpy as np

MOST = 0.95               # dull pain is never higher, a joint can always bear a little


def sharp(load, dull):
    """x^3 / (1 + x^3) with x = load / (1 - dull): 0.5 when the load is just what the joint can still bear."""
    x = (load / (1 - dull)) ** 3
    return x / (1 + x)


def signal(dull, sharp, tolerance=0.0):
    """What the policy is told. Pain tolerance: 0 = spare the joint, 1 = the task counts more; it scales the message, not the pain."""
    return (1 - 0.9 * tolerance) * np.concatenate([dull, sharp])


# ------------------------------------------------------------------------------------------------------------------------------
# Pain of a robot without a special failure model, computed on board from motor signals. Used by the demo (injury and fatigue are
# set by sliders) and in the training of the policies.

FADE = 0.5                # s, memory of the load
ALLOWED = 2.25            # a healthy joint has sharp pain 0.5 at 2.25 times its usual load


class LoadRate:
    """How fast the gearbox of every joint is used up, 1 = mean of the healthy robot at its usual work.

        effort = torque on the gearbox / usual + hits + sudden movement          rate = effort^4 (0.5 + 0.5 speed / usual)

    usual: dict with torque, speed, acceleration, effort of every joint (robots/NAME/numbers.json); weight of the robot in N"""

    def __init__(self, usual, inertia, weight=1.0):
        import torch
        self.T = lambda x: torch.tensor(np.asarray(x), dtype=torch.float32)
        self.torque, self.speed, self.peak, self.effort = (self.T(usual[k]) for k in ("torque", "speed", "acceleration", "effort"))
        self.inertia, self.weight, self.smooth = self.T(inertia), weight, torch.zeros(len(inertia))

    def step(self, dt, torque, speed, acceleration, force):
        torque, speed, acceleration, force = (self.T(x) for x in (torque, speed, acceleration, force))
        self.smooth += min(1.0, dt / 0.05) * (acceleration - self.smooth)
        effort = (torque - self.inertia * acceleration).abs() / self.torque + (force / self.weight - 1.2).clamp(min=0) + (self.smooth.abs() / self.peak - 1.2).clamp(min=0)
        return ((effort / self.effort) ** 4 * (0.5 + 0.5 * speed.abs() / self.speed)).numpy()


class OnboardPain:
    """injury (0 to 1, set from outside) and fatigue (grows with work above the usual one in about 40 min, goes with rest in 10 min) -> pain"""

    def __init__(self, usual, inertia, weight=1.0):
        self.rate, n = LoadRate(usual, inertia, weight), len(inertia)
        self.injury, self.fatigue, self.mean, self.work = (np.zeros(n) for _ in range(4))

    def reset(self):
        self.mean[:], self.work[:] = 0, 0
        self.rate.smooth[:] = 0

    def step(self, dt, torque, speed, acceleration, force, faster=1.0):
        r = self.rate.step(dt, torque, speed, acceleration, force)
        self.mean += dt / FADE * (r - self.mean)
        self.work += dt / 10 * (r - self.work)
        self.fatigue += faster * dt * ((1 - self.fatigue) * np.maximum(self.work - 1, 0) / 2400 - self.fatigue / 600)

    def dull(self):
        return np.clip(1 - (1 - self.injury) * (1 - self.fatigue), 0, MOST)

    def sharp(self):
        return sharp(self.mean ** 0.25 / ALLOWED, self.dull())
