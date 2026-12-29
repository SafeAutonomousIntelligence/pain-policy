# The pain policies without their pain signal

Is a pain policy better because it feels pain, or only because it was trained in another way? Here the same pain policies run the same cases as in [results/raw](../raw), but all pain inputs are zero. The joints fail as before, the robot feels nothing.

Distance to the first failure in m, mean of the eight failure models:

| Robot | Always gentle | Pain policy, signal off | Pain policy |
|---|---|---|---|
| Unitree G1 | 57 | 34 | 98 |
| Unitree H2 | 46 | 23 | 80 |
| Unitree Go1 | 87 | 60 | 109 |
| ANYmal C | 93 | 77 | 131 |
| Franka Panda | 4.8 | 4.9 | 12.1 |
| KUKA iiwa 14 | 10.8 | 10.4 | 16.1 |

One file per robot, 576 runs each: 3 trainings, 8 failure models, 24 cases. The fields are the same as in `results/raw`. The runs of the KUKA are in `results/raw/kuka_iiwa14.jsonl`, policy `untold`.

To repeat a run, set the signal to zero before calling `evaluate.one`:

```python
import numpy as np
import evaluate

evaluate.pain.signal = lambda dull, sharp, tolerance=0.0: np.zeros(2 * len(dull))
print(evaluate.one(("go1", "pain_1", "heat", 0, evaluate.LONG)))
```
