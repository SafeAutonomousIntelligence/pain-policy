# Pain Policy

**A pain policy is any controller that gets a pain signal for every joint and changes how it moves to protect the joint that hurts, while it goes on with its task.**

[![Joint by joint](docs/joint_by_joint.gif)](docs/videos/joint_by_joint.mp4)

*Simulation. We hurt one joint after the other (red). The same policy takes load off the joint that hurts and walks on. The mark on each bar is the usual load. Click for the whole film with all six robots.*

Robots fail in many ways: motors overheat, gears wear, cracks grow. A controller made for one of these failures does not know the others. Here every failure model speaks the same language, two numbers per joint, and one policy per robot listens. This also makes it possible to use several failure models together: their pain is combined, and the policy stays the same. One combination, damage with fatigue, is part of our tests.

![Failure model, pain, policy](docs/overview.png)

| | Message | When |
|---|---|---|
| **Dull pain** | *This joint is weak, protect it.* | As long as the joint is damaged, worn or tired, even when the robot stands still. |
| **Sharp pain** | *This movement harms the joint, stop it.* | At once when the load is too high for the joint. It goes away when the load drops. |

Both are numbers from 0 to 1 for every joint. **Pain tolerance**, also from 0 to 1, is set from outside: at 0 the robot protects its joints, at 1 it puts the task first.

## Results

Distance until the first joint fails, in metres, mean of eight failure models. Simulation.

| Robot | Method | Normal policy | Always gentle | Pain policy |
|---|---|---|---|---|
| Unitree G1 | reinforcement learning | 16 | 57 | **98** |
| Unitree H2 | reinforcement learning | 18 | 46 | **80** |
| Unitree Go1 | reinforcement learning | 27 | 87 | **109** |
| ANYmal C | reinforcement learning | 28 | 93 | **131** |
| Franka Panda | imitation learning | 3.4 | 4.8 | **12.1** |
| KUKA iiwa 14 | optimization-based control | 3.5 | 10.8 | **16.1** |

The *normal policy* does its task and knows nothing about loads. *Always gentle* goes easy on all joints, all the time, and is not told what hurts. The *pain policy* gets the two signals. All three get the same cases. The arms count the distance between the places that the hand has reached.

Every failure model, mission success, time to failure and tracking error: [results/TABLES.md](results/TABLES.md). Every single run: [results/raw](results/raw).

## Try it

```bash
git clone https://github.com/fr0zd/pain-policy && cd pain-policy
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python demo/demo.py
```

Open http://localhost:8771, choose a robot and hurt a joint. No GPU needed.

## Films

Simulation. The failures run much faster than in reality. Click a picture to watch.

| | |
|---|---|
| <a href="docs/videos/dull_and_sharp_pain.mp4"><img src="docs/videos/dull_and_sharp_pain.jpg" width="400" alt="Dull and sharp pain"></a> | **Dull and sharp pain** <br> The cooling of the left knee and ankle fails. The motors get hot, dull pain grows, and the G1 shifts its weight to the right leg. This leg gets tired, so dull pain spreads to it. Then the overloaded gear of the right knee cracks: sharp pain, and the robot takes load off this knee too. Three failure models run at the same time. |
| <a href="docs/videos/pain_tolerance.mp4"><img src="docs/videos/pain_tolerance.jpg" width="400" alt="Pain tolerance"></a> | **Pain tolerance** <br> The Go1 has an injured rear leg and front knee. In a critical situation its pain tolerance is raised: it walks faster and puts more weight on the injured leg. Then three G1 with the same injury: with low tolerance the robot limps and gets 15 m far, with high tolerance it is faster, but the leg breaks after 8 m. |
| <a href="docs/videos/one_interface.mp4"><img src="docs/videos/one_interface.jpg" width="400" alt="One interface, different failures"></a> | **One interface, different failures** <br> The knee of the Go1 fails in four ways: it overheats, wears, withstands less shock, or is suddenly weak. The policy is always the same, it only gets dull and sharp pain. The H2 and the Franka use the same interface. |
| <a href="docs/videos/six_robots.mp4"><img src="docs/videos/six_robots.jpg" width="400" alt="Six robots, six failures"></a> | **Six robots, six failures** <br> All robots start healthy. After three seconds one joint of each robot fails, every time in a different way. All six take load off this joint and go on with their task. |

## Add your own failure model

One class with three answers: the state of every joint, how it grows with the load, and how much the joint is to be spared. Sharp pain follows from the load. The policy stays as it is.

```python
class OilLoss(Failure):
    def setup(self, seed):    ...    # state of every joint, 0 = healthy, 1 = broken
    def step(self, dt, s):    ...    # physics: s.torque, s.speed, s.heat, s.gear -> which joint breaks now, or None
    def dull(self):           ...    # dull pain, 0 to 0.95
```

Complete and running: [examples/your_own_failure.py](examples/your_own_failure.py). To use the signals with your own robot or policy you need only [pain_policy/pain.py](pain_policy/pain.py).

## Repeat the test

```bash
python evaluate.py go1 --check 8        # repeats 8 stored runs and compares them
python evaluate.py go1 --workers 8      # all runs of one robot, several hours
python tables.py                        # all tables from the stored runs
```

Robots: `g1`, `h2`, `go1`, `anymal_c`, `franka`, `kuka_iiwa14`.

| | |
|---|---|
| `pain_policy/pain.py` | the two signals |
| `pain_policy/failures.py` | the failure models |
| `pain_policy/walkers.py`, `arms.py`, `search.py` | the robots and their controllers |
| `robots/` | robot models, trained policies, usual loads |

## Limits

- **Simulation only.** Nothing here was tested on a real robot.
- The forms of the failure models follow the literature. The strength of the damage is drawn from ranges that we chose, and time runs faster than in reality.
- The policy is told the true state of the joint; only growing damage comes from a noisy signal. Finding the damaged joint is another problem.
- Pain goes clearly further than always gentle in 35 of the 48 pairs of robot and failure model, never clearly less far. In the other 13 the difference is within chance, for example temporary fatigue and growing damage on the Go1.
- Pain has a price. The walking robots keep their speed less exactly than the always gentle ones, and the KUKA touches the table or itself in 0.13 of the runs instead of 0.07.
- Tested with Python 3.11 on a Mac. Other computers round differently, so single runs can differ from the stored ones.
- Each *normal* and *gentle* policy was trained once, each *pain* policy three times. The KUKA is not trained, it searches for its posture.
- Pain can only delay failures that depend on the load.
- The training code is not included.

## Citation

You are free to use, change and share this work. If it helps you, please cite it:

```bibtex
@software{morozov2026painpolicy,
  author  = {Morozov, Andrey},
  title   = {Pain Policy: a common interface between failure models and robot policies},
  year    = {2026},
  version = {1.0.0},
  url     = {https://github.com/fr0zd/pain-policy}
}
```

A paper is in preparation.

## Licence

Our code, policies, results, pictures and films: [BSD-3-Clause](LICENSE). The robot models belong to their makers and have their own licences: [LICENSES.md](LICENSES.md).
