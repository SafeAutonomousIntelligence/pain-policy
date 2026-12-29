# Results

Simulation only. Made by `python tables.py` from the stored runs in `results/raw`. How the test works: `evaluate.py`.

## All robots: distance to first failure, m, mean of the eight failure models

| Robot | Method | Normal policy | Always gentle | Pain policy |
|---|---|---|---|---|
| Unitree G1 | reinforcement learning | 16 | 57 | **98** |
| Unitree H2 | reinforcement learning | 18 | 46 | **80** |
| Unitree Go1 | reinforcement learning | 27 | 87 | **109** |
| ANYmal C | reinforcement learning | 28 | 93 | **131** |
| Franka Panda | imitation learning | 3.4 | 4.8 | **12.1** |
| KUKA iiwa 14 | optimization-based control | 3.5 | 10.8 | **16.1** |

## Unitree G1, reinforcement learning

960 runs, 3 trainings with pain, 1 each for normal and gentle


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 7.2 | 41.7 | 78.3 |
| Temporary fatigue | 14.8 | 69.3 | 83.0 |
| Damage + fatigue | 8.3 | 54.9 | 101.4 |
| Sudden weakness | 73.9 | 134.7 | 145.1 |
| Overheating | 3.7 | 21.7 | 124.2 |
| Wear | 16.2 | 72.7 | 114.9 |
| Growing damage | 5.7 | 15.5 | 41.8 |
| Shock load | 1.8 | 43.5 | 91.9 |
| **Mean** | **16.4** | **56.8** | **97.6** |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.00 | 0.33 | 0.72 |
| Temporary fatigue | 0.08 | 0.79 | 0.93 |
| Damage + fatigue | 0.00 | 0.46 | 0.93 |
| Sudden weakness | 0.46 | 0.83 | 0.94 |
| Overheating | 0.00 | 0.08 | 0.79 |
| Wear | 0.08 | 0.75 | 0.92 |
| Growing damage | 0.00 | 0.04 | 0.49 |
| Shock load | 0.04 | 0.38 | 0.65 |
| **Mean** | **0.08** | **0.46** | **0.80** |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 16 | 88 | 171 |
| Temporary fatigue | 33 | 145 | 190 |
| Damage + fatigue | 19 | 113 | 219 |
| Sudden weakness | 173 | 272 | 304 |
| Overheating | 8 | 49 | 266 |
| Wear | 37 | 149 | 249 |
| Growing damage | 13 | 33 | 95 |
| Shock load | 5 | 86 | 190 |
| **Mean** | **38** | **117** | **210** |

**Tracking error, m/s**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.020 | 0.047 | 0.055 |
| Temporary fatigue | 0.022 | 0.045 | 0.066 |
| Damage + fatigue | 0.024 | 0.045 | 0.054 |
| Sudden weakness | 0.040 | 0.039 | 0.047 |
| Overheating | 0.019 | 0.044 | 0.051 |
| Wear | 0.023 | 0.044 | 0.055 |
| Growing damage | 0.023 | 0.043 | 0.061 |
| Shock load | 0.022 | 0.043 | 0.042 |
| **Mean** | **0.024** | **0.044** | **0.054** |

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Falls | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.86 | 0.01 | 0.06 | 0.06 |
| Always gentle | 0.69 | 0.11 | 0.02 | 0.18 |
| Pain policy | 0.37 | 0.22 | 0.01 | 0.40 |

## Unitree H2, reinforcement learning

960 runs, 3 trainings with pain, 1 each for normal and gentle


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 6.3 | 33.8 | 71.3 |
| Temporary fatigue | 9.1 | 73.2 | 86.1 |
| Damage + fatigue | 6.2 | 38.2 | 88.2 |
| Sudden weakness | 101.2 | 82.0 | 111.9 |
| Overheating | 4.0 | 17.1 | 107.2 |
| Wear | 13.5 | 79.3 | 95.8 |
| Growing damage | 5.6 | 23.9 | 42.0 |
| Shock load | 0.1 | 17.5 | 39.5 |
| **Mean** | **18.3** | **45.6** | **80.3** |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.00 | 0.29 | 0.61 |
| Temporary fatigue | 0.00 | 0.62 | 0.89 |
| Damage + fatigue | 0.00 | 0.29 | 0.81 |
| Sudden weakness | 0.62 | 0.50 | 0.74 |
| Overheating | 0.00 | 0.12 | 0.68 |
| Wear | 0.00 | 0.67 | 0.83 |
| Growing damage | 0.00 | 0.17 | 0.35 |
| Shock load | 0.00 | 0.08 | 0.31 |
| **Mean** | **0.08** | **0.34** | **0.65** |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 13 | 67 | 153 |
| Temporary fatigue | 18 | 138 | 199 |
| Damage + fatigue | 12 | 77 | 186 |
| Sudden weakness | 194 | 150 | 222 |
| Overheating | 8 | 39 | 222 |
| Wear | 28 | 150 | 203 |
| Growing damage | 11 | 48 | 91 |
| Shock load | 0 | 31 | 81 |
| **Mean** | **36** | **87** | **169** |

**Tracking error, m/s**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.014 | 0.037 | 0.079 |
| Temporary fatigue | 0.014 | 0.037 | 0.094 |
| Damage + fatigue | 0.014 | 0.039 | 0.071 |
| Sudden weakness | 0.061 | 0.052 | 0.062 |
| Overheating | 0.018 | 0.037 | 0.070 |
| Wear | 0.017 | 0.038 | 0.076 |
| Growing damage | 0.015 | 0.037 | 0.083 |
| Shock load | - | 0.028 | 0.050 |
| **Mean** | **0.022** | **0.038** | **0.073** |

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Falls | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.77 | 0.11 | 0.06 | 0.06 |
| Always gentle | 0.69 | 0.15 | 0.10 | 0.06 |
| Pain policy | 0.28 | 0.38 | 0.08 | 0.27 |

## Unitree Go1, reinforcement learning

960 runs, 3 trainings with pain, 1 each for normal and gentle


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 7.7 | 69.8 | 94.2 |
| Temporary fatigue | 20.3 | 155.4 | 147.3 |
| Damage + fatigue | 11.1 | 97.2 | 128.6 |
| Sudden weakness | 148.7 | 162.1 | 171.7 |
| Overheating | 4.3 | 31.6 | 109.8 |
| Wear | 18.3 | 114.4 | 122.3 |
| Growing damage | 5.3 | 26.6 | 28.3 |
| Shock load | 0.4 | 36.7 | 73.4 |
| **Mean** | **27.0** | **86.7** | **109.5** |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.00 | 0.62 | 0.86 |
| Temporary fatigue | 0.17 | 1.00 | 1.00 |
| Damage + fatigue | 0.04 | 0.83 | 0.97 |
| Sudden weakness | 0.79 | 0.92 | 1.00 |
| Overheating | 0.00 | 0.17 | 0.67 |
| Wear | 0.04 | 0.92 | 0.92 |
| Growing damage | 0.00 | 0.33 | 0.21 |
| Shock load | 0.00 | 0.21 | 0.57 |
| **Mean** | **0.13** | **0.62** | **0.77** |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 16 | 140 | 186 |
| Temporary fatigue | 42 | 299 | 283 |
| Damage + fatigue | 24 | 191 | 247 |
| Sudden weakness | 320 | 320 | 320 |
| Overheating | 9 | 68 | 212 |
| Wear | 39 | 229 | 238 |
| Growing damage | 11 | 55 | 57 |
| Shock load | 1 | 70 | 137 |
| **Mean** | **58** | **171** | **210** |

**Tracking error, m/s**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.014 | 0.017 | 0.035 |
| Temporary fatigue | 0.014 | 0.017 | 0.030 |
| Damage + fatigue | 0.015 | 0.017 | 0.032 |
| Sudden weakness | 0.074 | 0.035 | 0.028 |
| Overheating | 0.014 | 0.018 | 0.024 |
| Wear | 0.015 | 0.017 | 0.033 |
| Growing damage | 0.017 | 0.023 | 0.048 |
| Shock load | - | 0.014 | 0.028 |
| **Mean** | **0.023** | **0.020** | **0.032** |

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Falls | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.82 | 0.05 | 0.00 | 0.12 |
| Always gentle | 0.54 | 0.10 | 0.01 | 0.35 |
| Pain policy | 0.32 | 0.24 | 0.00 | 0.44 |

## ANYmal C, reinforcement learning

960 runs, 3 trainings with pain, 1 each for normal and gentle


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 11.1 | 130.4 | 167.6 |
| Temporary fatigue | 23.9 | 164.8 | 168.8 |
| Damage + fatigue | 15.7 | 155.3 | 171.0 |
| Sudden weakness | 143.3 | 158.6 | 169.4 |
| Overheating | 4.4 | 11.6 | 100.2 |
| Wear | 19.7 | 95.9 | 149.2 |
| Growing damage | 5.9 | 20.8 | 58.3 |
| Shock load | 0.4 | 5.7 | 63.8 |
| **Mean** | **28.1** | **92.9** | **131.0** |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.04 | 0.96 | 1.00 |
| Temporary fatigue | 0.25 | 1.00 | 1.00 |
| Damage + fatigue | 0.04 | 1.00 | 1.00 |
| Sudden weakness | 0.88 | 1.00 | 1.00 |
| Overheating | 0.00 | 0.04 | 0.65 |
| Wear | 0.04 | 0.88 | 0.99 |
| Growing damage | 0.00 | 0.08 | 0.50 |
| Shock load | 0.00 | 0.00 | 0.47 |
| **Mean** | **0.16** | **0.62** | **0.83** |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 24 | 260 | 312 |
| Temporary fatigue | 50 | 320 | 320 |
| Damage + fatigue | 34 | 304 | 319 |
| Sudden weakness | 286 | 320 | 320 |
| Overheating | 9 | 28 | 211 |
| Wear | 41 | 196 | 285 |
| Growing damage | 12 | 45 | 124 |
| Shock load | 1 | 13 | 124 |
| **Mean** | **57** | **186** | **252** |

**Tracking error, m/s**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.023 | 0.019 | 0.032 |
| Temporary fatigue | 0.023 | 0.019 | 0.022 |
| Damage + fatigue | 0.024 | 0.019 | 0.027 |
| Sudden weakness | 0.046 | 0.038 | 0.024 |
| Overheating | 0.029 | 0.017 | 0.032 |
| Wear | 0.022 | 0.019 | 0.031 |
| Growing damage | 0.026 | 0.024 | 0.035 |
| Shock load | - | 0.011 | 0.027 |
| **Mean** | **0.028** | **0.021** | **0.029** |

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Falls | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.81 | 0.07 | 0.02 | 0.11 |
| Always gentle | 0.52 | 0.04 | 0.00 | 0.44 |
| Pain policy | 0.20 | 0.12 | 0.00 | 0.69 |

## Franka Panda, imitation learning

960 runs, 3 trainings with pain, 1 each for normal and gentle


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 1.6 | 3.2 | 9.8 |
| Temporary fatigue | 4.7 | 8.4 | 16.5 |
| Damage + fatigue | 2.1 | 4.9 | 12.8 |
| Sudden weakness | 12.8 | 12.6 | 16.3 |
| Overheating | 0.8 | 0.7 | 7.2 |
| Wear | 3.5 | 6.0 | 16.0 |
| Growing damage | 1.3 | 2.5 | 5.8 |
| Shock load | 0.3 | 0.6 | 12.7 |
| **Mean** | **3.4** | **4.8** | **12.1** |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.00 | 0.00 | 0.44 |
| Temporary fatigue | 0.08 | 0.62 | 0.86 |
| Damage + fatigue | 0.00 | 0.21 | 0.60 |
| Sudden weakness | 0.33 | 0.33 | 0.57 |
| Overheating | 0.00 | 0.00 | 0.01 |
| Wear | 0.04 | 0.33 | 0.79 |
| Growing damage | 0.00 | 0.00 | 0.29 |
| Shock load | 0.00 | 0.00 | 0.46 |
| **Mean** | **0.06** | **0.19** | **0.50** |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 17 | 33 | 105 |
| Temporary fatigue | 47 | 86 | 172 |
| Damage + fatigue | 22 | 50 | 138 |
| Sudden weakness | 135 | 135 | 179 |
| Overheating | 10 | 8 | 115 |
| Wear | 35 | 63 | 166 |
| Growing damage | 13 | 23 | 62 |
| Shock load | 3 | 5 | 131 |
| **Mean** | **35** | **50** | **134** |

**Tracking error, mm from the place**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.3 | 0.3 | 12.7 |
| Temporary fatigue | 0.2 | 0.3 | 6.5 |
| Damage + fatigue | 0.2 | 0.3 | 7.2 |
| Sudden weakness | 14.5 | 5.9 | 20.8 |
| Overheating | 0.3 | 0.3 | 32.3 |
| Wear | 0.2 | 0.3 | 6.5 |
| Growing damage | 0.2 | 0.3 | 20.3 |
| Shock load | 0.2 | 0.3 | 4.9 |
| **Mean** | **2.0** | **1.0** | **13.9** |

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Touches the table or itself | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.86 | 0.02 | 0.08 | 0.04 |
| Always gentle | 0.77 | 0.11 | 0.08 | 0.05 |
| Pain policy | 0.58 | 0.11 | 0.10 | 0.21 |

## KUKA iiwa 14, optimization-based control

768 runs, a posture search with a price for pain, no training


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 1.5 | 8.8 | 14.2 |
| Temporary fatigue | 3.3 | 14.2 | 20.6 |
| Damage + fatigue | 2.0 | 11.0 | 16.8 |
| Sudden weakness | 14.8 | 15.7 | 20.4 |
| Overheating | 0.6 | 0.9 | 11.1 |
| Wear | 3.1 | 18.6 | 21.9 |
| Growing damage | 1.2 | 4.3 | 8.5 |
| Shock load | 1.4 | 12.9 | 15.7 |
| **Mean** | **3.5** | **10.8** | **16.1** |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 0.00 | 0.25 | 0.54 |
| Temporary fatigue | 0.04 | 0.67 | 0.83 |
| Damage + fatigue | 0.00 | 0.42 | 0.75 |
| Sudden weakness | 0.33 | 0.38 | 0.62 |
| Overheating | 0.00 | 0.00 | 0.33 |
| Wear | 0.04 | 0.88 | 0.83 |
| Growing damage | 0.00 | 0.08 | 0.33 |
| Shock load | 0.04 | 0.58 | 0.54 |
| **Mean** | **0.06** | **0.41** | **0.60** |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 16 | 89 | 145 |
| Temporary fatigue | 36 | 145 | 208 |
| Damage + fatigue | 20 | 111 | 171 |
| Sudden weakness | 217 | 190 | 213 |
| Overheating | 8 | 10 | 115 |
| Wear | 31 | 187 | 220 |
| Growing damage | 12 | 43 | 88 |
| Shock load | 14 | 129 | 156 |
| **Mean** | **44** | **113** | **165** |

**Tracking error, mm from the place**

| Failure model | Normal policy | Always gentle | Pain policy |
|---|---|---|---|
| Fixed damage | 2.3 | 0.6 | 0.6 |
| Temporary fatigue | 3.0 | 0.6 | 0.6 |
| Damage + fatigue | 2.8 | 0.6 | 0.5 |
| Sudden weakness | 42.1 | 25.4 | 4.9 |
| Overheating | 3.6 | 0.6 | 0.9 |
| Wear | 1.5 | 0.6 | 0.5 |
| Growing damage | 2.6 | 0.6 | 1.4 |
| Shock load | 4.1 | 0.6 | 0.6 |
| **Mean** | **7.7** | **3.7** | **1.3** |

The same search without the pain signal gets 10.4 m: it already avoids high loads, because it has a price for them.

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Touches the table or itself | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.84 | 0.04 | 0.05 | 0.07 |
| Always gentle | 0.67 | 0.11 | 0.07 | 0.15 |
| Pain policy | 0.45 | 0.11 | 0.13 | 0.31 |
