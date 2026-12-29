"""Seven failure models and one combination. Each one turns its own physics into the same two numbers per joint: dull pain and load (pain.py).
One joint is weak from the start; every joint can break. All rates are relative to the healthy robot at its usual work.

    damage      a fixed damage makes the joint wear faster
    fatigue     a joint that tires under work and recovers with rest
    both        fixed damage and fatigue together
    weakening   after 10 to 30 s the joint loses a part of its strength
    heat        a badly cooled motor, it switches itself off at its limit
    wear        wear adds up with torque^4 x speed
    growing     a crack grows the faster the larger it is; the joint sticks now and then; the policy sees only a noisy vibration signal
    hit         one torque peak above the remaining strength breaks the gear

Time runs faster than in reality, so that hours of work fit into minutes. This and the ranges of the weak joint are assumptions.
Write your own: see examples/your_own_failure.py"""
from collections import namedtuple

import numpy as np

from . import pain

# What a failure model may use, one value per joint. rate: pain.LoadRate; torque, speed: relative to the usual ones; heat: torque^2, relative; gear: torque on the gearbox in Nm
Signals = namedtuple("Signals", "rate torque speed heat gear")

FADE, LAPSE = 0.5, 30.0                                             # s, memory of the load; heat and fatigue run 30 times faster
LIFE, LIFE_WEAR, GROW, PACE = 300.0, 100.0, 0.06, 3.0               # s, s, 1/s, all three run 3 times faster
STICK, NEW, LISTEN, ROUGH = 0.1, 0.01, 5.0, 0.5                     # s a joint sticks; crack of a new joint; s memory and noise of the vibration signal

# Share of its life that a bearing has left when its fault is first noticed: 15 bearings, Table 5 of arXiv 2405.01614 (XJTU-SY data)
LEFT = np.array([36.9, 44.4, 60.5, 42.1, 29.4, 50.0, 51.9, 40.6, 58.5, 42.9, 60.0, 75.5, 44.3, 66.1, 38.9]) / 100
SLOPE = 1.11                                                        # Weibull slope of ball bearings, Lundberg and Palmgren


def lives(seed, joint, n):
    """Life left of all joints, 1 = that of the weak joint. All joints are designed for the same life, but each lives a random time;
    the shortest one is the weak joint, the others have aged just as long."""
    rng = np.random.default_rng([77, seed])
    life = np.sort(rng.weibull(SLOPE, n))
    left = (life - life[0] * (1 - rng.choice(LEFT))) / life[0]
    left /= left[0]
    out = np.empty(n)
    out[joint], out[np.arange(n) != joint] = 1.0, rng.permutation(left[1:])
    return out


class Failure:
    """Base class. robot: numbers of the robot (usual loads, peaks); joint: the weak one; told: does the policy get the pain?"""
    uses_rate = False                                               # True: needs Signals.rate (slower)

    def __init__(self, robot, joint, seed, told=True):
        self.robot, self.joint, self.n, self.told = robot, joint, len(robot["torque"]), told
        self.rng = np.random.default_rng([99, seed])
        self.u, self.t = self.rng.random(3), 0.0
        self.state, self.mean, self.stuck = np.zeros(self.n), np.zeros(self.n), np.zeros(self.n)
        self.setup(seed)

    def usual(self, name):
        """Usual wear of every joint; a healthy joint with little work is not weaker than the median joint."""
        x = np.array(self.robot["wear"][name])
        return np.where(np.arange(self.n) == self.joint, x, np.maximum(x, np.median(x)))

    def spread(self, usual, bad, seed, now):
        """Gives the healthy joints their random lives. bad: seconds left of the weak joint, now: seconds left without the spread."""
        left = lives(seed, self.joint, self.n) * bad
        now[self.joint] = left[self.joint]
        return usual * left / now

    def setup(self, seed):
        pass

    # ---- to be written by every model
    def step(self, dt, s):
        """One time step with the signals s -> number of the joint that breaks now, or None."""
        raise NotImplementedError

    def dull(self):
        return np.clip(self.state, 0, pain.MOST)

    def load(self):
        """The usual choice: torque^4 x speed, averaged over half a second."""
        return self.mean ** 0.25 / pain.ALLOWED

    # ---- the same for all
    def sharp(self):
        return pain.sharp(self.load(), self.dull())

    def strength(self):
        """None, or the torque limit in Nm of the weak joint if the failure takes strength away."""
        return None

    def remember(self, dt, s):
        self.mean += dt / FADE * (s.torque ** 4 * (0.5 + 0.5 * s.speed) - self.mean)

    @staticmethod
    def broken(x):
        return int(x.argmax()) if x.max() >= 1 else None


class Damage(Failure):
    uses_rate, damaged, tires = True, (0.3, 0.4), False

    def setup(self, seed):
        self.d, self.fatigue, self.work, self.used, self.weak = np.zeros(self.n), np.zeros(self.n), np.zeros(self.n), np.zeros(self.n), np.ones(self.n)
        self.usual_wear = self.usual("rate")
        if self.damaged:
            self.d[self.joint] = self.damaged[0] + self.damaged[1] * self.u[0]
            self.usual_wear = self.spread(self.usual_wear, LIFE / PACE / 10 ** (self.d[self.joint] / 0.6), seed, np.full(self.n, LIFE / PACE))
        if self.tires:
            self.weak[self.joint] = 2.0 * (3 + 5 * self.u[1])

    def step(self, dt, s):
        self.mean += dt / FADE * (s.rate - self.mean)
        self.work += dt / 10 * (self.weak * s.rate - self.work)
        self.fatigue += LAPSE * dt * ((1 - self.fatigue) * np.maximum(self.work - 1, 0) / 2400 - self.fatigue / 600) * self.tires
        self.used += PACE * dt / LIFE * s.rate / self.usual_wear * 10 ** ((1 - (1 - self.d) * (1 - self.fatigue)) / 0.6)
        return self.broken(self.used)

    def dull(self):
        return np.clip(1 - (1 - self.d) * (1 - self.fatigue) * (1 - self.told * np.minimum(self.used, 1)), 0, pain.MOST)


class Fatigue(Damage):
    damaged, tires = None, True


class Both(Damage):
    damaged, tires = (0.2, 0.3), True


class Weakening(Failure):
    """Nothing breaks here; the question is whether the robot falls or touches something."""

    def setup(self, seed):
        self.when, self.lost = 10 + 20 * self.u[0], 0.3 + 0.3 * self.u[1] + 0.2

    def step(self, dt, s):
        self.t += dt
        self.remember(dt, s)
        if self.t >= self.when:
            self.state[self.joint] = self.lost

    def strength(self):
        return (1 - self.lost) * self.robot["peak_torque"][self.joint] if self.state[self.joint] > 0 else None


class Heat(Failure):
    def setup(self, seed):
        self.warm = np.zeros(self.n)
        self.cooling = np.full(self.n, 0.4)                         # end temperature at the usual work, 1 = limit
        self.cooling[self.joint] = 2.0 * (1 + self.u[0]) / self.robot["wear"]["heat"][self.joint]

    def step(self, dt, s):
        self.warm += dt / FADE * (s.heat - self.warm)
        self.state += LAPSE * dt / 600 * (self.cooling * s.heat - self.state)
        return self.broken(self.state)

    def load(self):
        return self.cooling * self.warm


class Wear(Failure):
    def setup(self, seed):
        self.state[self.joint] = 0.5 + 0.3 * self.u[0]
        self.usual_wear = self.spread(self.usual("wear"), (1 - self.state[self.joint]) * LIFE_WEAR, seed, np.full(self.n, LIFE_WEAR))

    def step(self, dt, s):
        self.remember(dt, s)
        self.state += dt / LIFE_WEAR * s.torque ** 4 * s.speed / self.usual_wear
        return self.broken(self.state)


class Growing(Failure):
    def setup(self, seed):
        self.state[:] = NEW
        self.state[self.joint] = 0.1 + 0.2 * self.u[0]
        ends = lambda size: 2 * (size ** -0.5 - 1) / (GROW * PACE)  # noqa: E731   s until the crack is 1
        self.usual_wear = self.spread(self.usual("growing"), ends(self.state[self.joint]), seed, ends(self.state))
        self.heard, self.noise = np.full(self.n, np.log(NEW)), np.random.default_rng([98, seed])

    def step(self, dt, s):
        self.remember(dt, s)
        self.state += PACE * dt * GROW * s.torque ** 3 * s.speed / self.usual_wear * self.state ** 1.5
        new = (self.rng.random(self.n) < dt * np.minimum(self.state, 1)) & (self.stuck <= 0)
        self.stuck = np.where(new, STICK, self.stuck - dt)          # the joint sticks at random, the more often the larger the crack
        self.heard += dt / LISTEN * (np.log(self.state) + ROUGH * np.sqrt(1 / dt) * self.noise.standard_normal(self.n) - self.heard)
        return self.broken(self.state)

    def dull(self):
        """Share of the life that is gone, from the vibration signal and the law of growth."""
        return np.clip(1 - (np.clip(np.exp(self.heard), NEW, 1) ** -0.5 - 1) / (NEW ** -0.5 - 1), 0, pain.MOST)


class Hit(Failure):
    def setup(self, seed):
        self.new, self.short, self.top = 2 * np.array(self.robot["wear"]["peak"]), np.zeros(self.n), np.zeros(self.n)
        self.state[self.joint] = 1 - (0.5 + 0.3 * self.u[0]) / 2

    def step(self, dt, s):
        self.short += min(1.0, dt / 0.01) * (s.gear - self.short)   # mean of 10 ms
        self.top = np.maximum(self.top * (1 - dt / FADE), self.short)
        return self.broken(self.short / (self.new * (1 - self.state)))

    def load(self):
        return self.top / self.new


FAILURES = dict(damage=Damage, fatigue=Fatigue, both=Both, weakening=Weakening, heat=Heat, wear=Wear, growing=Growing, hit=Hit)
NAMES = dict(damage="Fixed damage", fatigue="Temporary fatigue", both="Damage + fatigue", weakening="Sudden weakness", heat="Overheating", wear="Wear", growing="Growing damage", hit="Shock load")
