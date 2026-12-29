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

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 7.2 | 41.7 | 78.3 | +36.6 (+18.2 to +56.5) | clear |
| Temporary fatigue | 14.8 | 69.3 | 83.0 | +13.6 (-5.9 to +33.0) |  |
| Damage + fatigue | 8.3 | 54.9 | 101.4 | +46.5 (+27.7 to +66.5) | clear |
| Sudden weakness | 73.9 | 134.7 | 145.1 | +10.4 (-11.0 to +35.8) |  |
| Overheating | 3.7 | 21.7 | 124.2 | +102.5 (+76.6 to +128.4) | clear |
| Wear | 16.2 | 72.7 | 114.9 | +42.3 (+22.4 to +63.1) | clear |
| Growing damage | 5.7 | 15.5 | 41.8 | +26.2 (+16.1 to +38.1) | clear |
| Shock load | 1.8 | 43.5 | 91.9 | +48.4 (+22.1 to +76.1) | clear |
| **Mean** | **16.4** | **56.8** | **97.6** | 1.72 times as far as gentle (1.46 to 2.04) | |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.00 | 0.33 | 0.72 | +0.39 (+0.15 to +0.62) | clear |
| Temporary fatigue | 0.08 | 0.79 | 0.93 | +0.14 (-0.04 to +0.31) |  |
| Damage + fatigue | 0.00 | 0.46 | 0.93 | +0.47 (+0.28 to +0.67) | clear |
| Sudden weakness | 0.46 | 0.83 | 0.94 | +0.11 (-0.06 to +0.28) |  |
| Overheating | 0.00 | 0.08 | 0.79 | +0.71 (+0.51 to +0.89) | clear |
| Wear | 0.08 | 0.75 | 0.92 | +0.17 (+0.01 to +0.33) | clear |
| Growing damage | 0.00 | 0.04 | 0.49 | +0.44 (+0.26 to +0.64) | clear |
| Shock load | 0.04 | 0.38 | 0.65 | +0.28 (+0.08 to +0.47) | clear |
| **Mean** | **0.08** | **0.46** | **0.80** | pain / gentle 1.74 (1.46 to 2.12) | |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 16 | 88 | 171 | +83 (+46 to +125) | clear |
| Temporary fatigue | 33 | 145 | 190 | +45 (+7 to +82) | clear |
| Damage + fatigue | 19 | 113 | 219 | +106 (+68 to +145) | clear |
| Sudden weakness | 173 | 272 | 304 | +33 (-2 to +73) |  |
| Overheating | 8 | 49 | 266 | +217 (+165 to +263) | clear |
| Wear | 37 | 149 | 249 | +100 (+61 to +139) | clear |
| Growing damage | 13 | 33 | 95 | +62 (+39 to +87) | clear |
| Shock load | 5 | 86 | 190 | +104 (+57 to +149) | clear |
| **Mean** | **38** | **117** | **210** | pain / gentle 1.80 (1.54 to 2.14) | |

**Tracking error, m/s**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.020 | 0.047 | 0.055 | +0.009 (-0.002 to +0.023) |  |
| Temporary fatigue | 0.022 | 0.045 | 0.066 | +0.022 (+0.008 to +0.038) | clear |
| Damage + fatigue | 0.024 | 0.045 | 0.054 | +0.008 (-0.003 to +0.022) |  |
| Sudden weakness | 0.040 | 0.039 | 0.047 | +0.008 (-0.002 to +0.020) |  |
| Overheating | 0.019 | 0.044 | 0.051 | +0.007 (-0.004 to +0.022) |  |
| Wear | 0.023 | 0.044 | 0.055 | +0.011 (-0.001 to +0.027) |  |
| Growing damage | 0.023 | 0.043 | 0.061 | +0.018 (+0.006 to +0.032) | clear |
| Shock load | 0.022 | 0.043 | 0.042 | -0.001 (-0.010 to +0.010) |  |
| **Mean** | **0.024** | **0.044** | **0.054** |  | |

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Falls | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.86 | 0.01 | 0.06 | 0.06 |
| Always gentle | 0.69 | 0.11 | 0.02 | 0.18 |
| Pain policy | 0.37 | 0.22 | 0.01 | 0.40 |

## Unitree H2, reinforcement learning

960 runs, 3 trainings with pain, 1 each for normal and gentle


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 6.3 | 33.8 | 71.3 | +37.6 (+19.8 to +56.8) | clear |
| Temporary fatigue | 9.1 | 73.2 | 86.1 | +12.9 (-6.3 to +30.4) |  |
| Damage + fatigue | 6.2 | 38.2 | 88.2 | +50.0 (+28.8 to +72.8) | clear |
| Sudden weakness | 101.2 | 82.0 | 111.9 | +29.9 (-5.2 to +65.1) |  |
| Overheating | 4.0 | 17.1 | 107.2 | +90.1 (+63.5 to +116.7) | clear |
| Wear | 13.5 | 79.3 | 95.8 | +16.5 (-5.4 to +41.2) |  |
| Growing damage | 5.6 | 23.9 | 42.0 | +18.1 (+3.7 to +34.0) | clear |
| Shock load | 0.1 | 17.5 | 39.5 | +22.0 (-3.4 to +47.8) |  |
| **Mean** | **18.3** | **45.6** | **80.3** | 1.76 times as far as gentle (1.48 to 2.11) | |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.00 | 0.29 | 0.61 | +0.32 (+0.12 to +0.51) | clear |
| Temporary fatigue | 0.00 | 0.62 | 0.89 | +0.26 (+0.10 to +0.44) | clear |
| Damage + fatigue | 0.00 | 0.29 | 0.81 | +0.51 (+0.32 to +0.71) | clear |
| Sudden weakness | 0.62 | 0.50 | 0.74 | +0.24 (-0.04 to +0.50) |  |
| Overheating | 0.00 | 0.12 | 0.68 | +0.56 (+0.33 to +0.75) | clear |
| Wear | 0.00 | 0.67 | 0.83 | +0.17 (+0.00 to +0.36) |  |
| Growing damage | 0.00 | 0.17 | 0.35 | +0.18 (-0.04 to +0.39) |  |
| Shock load | 0.00 | 0.08 | 0.31 | +0.22 (-0.04 to +0.49) |  |
| **Mean** | **0.08** | **0.34** | **0.65** | pain / gentle 1.89 (1.45 to 2.56) | |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 13 | 67 | 153 | +86 (+48 to +127) | clear |
| Temporary fatigue | 18 | 138 | 199 | +61 (+9 to +115) | clear |
| Damage + fatigue | 12 | 77 | 186 | +108 (+62 to +157) | clear |
| Sudden weakness | 194 | 150 | 222 | +72 (-1 to +146) |  |
| Overheating | 8 | 39 | 222 | +183 (+129 to +233) | clear |
| Wear | 28 | 150 | 203 | +53 (+4 to +102) | clear |
| Growing damage | 11 | 48 | 91 | +43 (+11 to +77) | clear |
| Shock load | 0 | 31 | 81 | +50 (-2 to +104) |  |
| **Mean** | **36** | **87** | **169** | pain / gentle 1.94 (1.58 to 2.37) | |

**Tracking error, m/s**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.014 | 0.037 | 0.079 | +0.042 (+0.028 to +0.056) | clear |
| Temporary fatigue | 0.014 | 0.037 | 0.094 | +0.058 (+0.028 to +0.100) | clear |
| Damage + fatigue | 0.014 | 0.039 | 0.071 | +0.032 (+0.021 to +0.044) | clear |
| Sudden weakness | 0.061 | 0.052 | 0.062 | +0.010 (-0.001 to +0.023) |  |
| Overheating | 0.018 | 0.037 | 0.070 | +0.033 (+0.020 to +0.047) | clear |
| Wear | 0.017 | 0.038 | 0.076 | +0.038 (+0.024 to +0.053) | clear |
| Growing damage | 0.015 | 0.037 | 0.083 | +0.046 (+0.028 to +0.065) | clear |
| Shock load | - | 0.028 | 0.050 | +0.022 (+0.010 to +0.032) | clear |
| **Mean** | **0.022** | **0.038** | **0.073** |  | |

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Falls | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.77 | 0.11 | 0.06 | 0.06 |
| Always gentle | 0.69 | 0.15 | 0.10 | 0.06 |
| Pain policy | 0.28 | 0.38 | 0.08 | 0.27 |

## Unitree Go1, reinforcement learning

960 runs, 3 trainings with pain, 1 each for normal and gentle


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 7.7 | 69.8 | 94.2 | +24.5 (+6.4 to +43.1) | clear |
| Temporary fatigue | 20.3 | 155.4 | 147.3 | -8.1 (-20.8 to +3.9) |  |
| Damage + fatigue | 11.1 | 97.2 | 128.6 | +31.4 (+9.0 to +54.8) | clear |
| Sudden weakness | 148.7 | 162.1 | 171.7 | +9.6 (+2.3 to +18.6) | clear |
| Overheating | 4.3 | 31.6 | 109.8 | +78.2 (+43.0 to +112.4) | clear |
| Wear | 18.3 | 114.4 | 122.3 | +7.9 (-17.3 to +32.6) |  |
| Growing damage | 5.3 | 26.6 | 28.3 | +1.7 (-5.7 to +9.8) |  |
| Shock load | 0.4 | 36.7 | 73.4 | +36.8 (+17.4 to +59.8) | clear |
| **Mean** | **27.0** | **86.7** | **109.5** | 1.26 times as far as gentle (1.12 to 1.44) | |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.00 | 0.62 | 0.86 | +0.24 (+0.04 to +0.46) | clear |
| Temporary fatigue | 0.17 | 1.00 | 1.00 | +0.00 (+0.00 to +0.00) |  |
| Damage + fatigue | 0.04 | 0.83 | 0.97 | +0.14 (+0.01 to +0.29) | clear |
| Sudden weakness | 0.79 | 0.92 | 1.00 | +0.08 (+0.00 to +0.21) |  |
| Overheating | 0.00 | 0.17 | 0.67 | +0.50 (+0.28 to +0.71) | clear |
| Wear | 0.04 | 0.92 | 0.92 | +0.00 (-0.12 to +0.12) |  |
| Growing damage | 0.00 | 0.33 | 0.21 | -0.12 (-0.26 to -0.01) | clear |
| Shock load | 0.00 | 0.21 | 0.57 | +0.36 (+0.17 to +0.54) | clear |
| **Mean** | **0.13** | **0.62** | **0.77** | pain / gentle 1.24 (1.12 to 1.40) | |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 16 | 140 | 186 | +46 (+10 to +82) | clear |
| Temporary fatigue | 42 | 299 | 283 | -16 (-40 to +6) |  |
| Damage + fatigue | 24 | 191 | 247 | +56 (+16 to +97) | clear |
| Sudden weakness | 320 | 320 | 320 | +0 (+0 to +1) |  |
| Overheating | 9 | 68 | 212 | +144 (+77 to +206) | clear |
| Wear | 39 | 229 | 238 | +9 (-34 to +51) |  |
| Growing damage | 11 | 55 | 57 | +2 (-11 to +15) |  |
| Shock load | 1 | 70 | 137 | +68 (+32 to +108) | clear |
| **Mean** | **58** | **171** | **210** | pain / gentle 1.23 (1.10 to 1.38) | |

**Tracking error, m/s**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.014 | 0.017 | 0.035 | +0.018 (+0.007 to +0.033) | clear |
| Temporary fatigue | 0.014 | 0.017 | 0.030 | +0.013 (+0.005 to +0.026) | clear |
| Damage + fatigue | 0.015 | 0.017 | 0.032 | +0.015 (+0.004 to +0.030) | clear |
| Sudden weakness | 0.074 | 0.035 | 0.028 | -0.007 (-0.036 to +0.016) |  |
| Overheating | 0.014 | 0.018 | 0.024 | +0.006 (-0.002 to +0.015) |  |
| Wear | 0.015 | 0.017 | 0.033 | +0.016 (+0.006 to +0.028) | clear |
| Growing damage | 0.017 | 0.023 | 0.048 | +0.025 (+0.014 to +0.037) | clear |
| Shock load | - | 0.014 | 0.028 | +0.014 (+0.006 to +0.024) | clear |
| **Mean** | **0.023** | **0.020** | **0.032** |  | |

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Falls | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.82 | 0.05 | 0.00 | 0.12 |
| Always gentle | 0.54 | 0.10 | 0.01 | 0.35 |
| Pain policy | 0.32 | 0.24 | 0.00 | 0.44 |

## ANYmal C, reinforcement learning

960 runs, 3 trainings with pain, 1 each for normal and gentle


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 11.1 | 130.4 | 167.6 | +37.2 (+22.4 to +54.7) | clear |
| Temporary fatigue | 23.9 | 164.8 | 168.8 | +4.0 (+0.1 to +9.5) | clear |
| Damage + fatigue | 15.7 | 155.3 | 171.0 | +15.7 (+7.1 to +27.4) | clear |
| Sudden weakness | 143.3 | 158.6 | 169.4 | +10.7 (+7.2 to +14.5) | clear |
| Overheating | 4.4 | 11.6 | 100.2 | +88.6 (+60.7 to +116.4) | clear |
| Wear | 19.7 | 95.9 | 149.2 | +53.4 (+33.1 to +75.0) | clear |
| Growing damage | 5.9 | 20.8 | 58.3 | +37.5 (+21.7 to +56.0) | clear |
| Shock load | 0.4 | 5.7 | 63.8 | +58.1 (+34.8 to +85.0) | clear |
| **Mean** | **28.1** | **92.9** | **131.0** | 1.41 times as far as gentle (1.31 to 1.52) | |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.04 | 0.96 | 1.00 | +0.04 (+0.00 to +0.12) |  |
| Temporary fatigue | 0.25 | 1.00 | 1.00 | +0.00 (+0.00 to +0.00) |  |
| Damage + fatigue | 0.04 | 1.00 | 1.00 | +0.00 (+0.00 to +0.00) |  |
| Sudden weakness | 0.88 | 1.00 | 1.00 | +0.00 (+0.00 to +0.00) |  |
| Overheating | 0.00 | 0.04 | 0.65 | +0.61 (+0.42 to +0.79) | clear |
| Wear | 0.04 | 0.88 | 0.99 | +0.11 (+0.00 to +0.25) |  |
| Growing damage | 0.00 | 0.08 | 0.50 | +0.42 (+0.22 to +0.62) | clear |
| Shock load | 0.00 | 0.00 | 0.47 | +0.47 (+0.29 to +0.67) | clear |
| **Mean** | **0.16** | **0.62** | **0.83** | pain / gentle 1.33 (1.26 to 1.41) | |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 24 | 260 | 312 | +52 (+26 to +83) | clear |
| Temporary fatigue | 50 | 320 | 320 | +0 (+0 to +0) |  |
| Damage + fatigue | 34 | 304 | 319 | +16 (+2 to +34) | clear |
| Sudden weakness | 286 | 320 | 320 | +0 (+0 to +0) |  |
| Overheating | 9 | 28 | 211 | +183 (+127 to +237) | clear |
| Wear | 41 | 196 | 285 | +89 (+52 to +128) | clear |
| Growing damage | 12 | 45 | 124 | +79 (+45 to +120) | clear |
| Shock load | 1 | 13 | 124 | +111 (+67 to +163) | clear |
| **Mean** | **57** | **186** | **252** | pain / gentle 1.36 (1.27 to 1.46) | |

**Tracking error, m/s**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.023 | 0.019 | 0.032 | +0.013 (+0.004 to +0.024) | clear |
| Temporary fatigue | 0.023 | 0.019 | 0.022 | +0.003 (-0.004 to +0.015) |  |
| Damage + fatigue | 0.024 | 0.019 | 0.027 | +0.008 (+0.001 to +0.017) | clear |
| Sudden weakness | 0.046 | 0.038 | 0.024 | -0.014 (-0.027 to -0.004) | clear |
| Overheating | 0.029 | 0.017 | 0.032 | +0.015 (+0.008 to +0.022) | clear |
| Wear | 0.022 | 0.019 | 0.031 | +0.012 (+0.003 to +0.023) | clear |
| Growing damage | 0.026 | 0.024 | 0.035 | +0.012 (+0.004 to +0.020) | clear |
| Shock load | - | 0.011 | 0.027 | +0.016 (+0.011 to +0.022) | clear |
| **Mean** | **0.028** | **0.021** | **0.029** |  | |

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Falls | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.81 | 0.07 | 0.02 | 0.11 |
| Always gentle | 0.52 | 0.04 | 0.00 | 0.44 |
| Pain policy | 0.20 | 0.12 | 0.00 | 0.69 |

## Franka Panda, imitation learning

960 runs, 3 trainings with pain, 1 each for normal and gentle


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 1.6 | 3.2 | 9.8 | +6.6 (+3.4 to +10.2) | clear |
| Temporary fatigue | 4.7 | 8.4 | 16.5 | +8.2 (+5.7 to +10.8) | clear |
| Damage + fatigue | 2.1 | 4.9 | 12.8 | +7.9 (+4.4 to +11.7) | clear |
| Sudden weakness | 12.8 | 12.6 | 16.3 | +3.8 (-0.4 to +8.6) |  |
| Overheating | 0.8 | 0.7 | 7.2 | +6.5 (+3.4 to +9.9) | clear |
| Wear | 3.5 | 6.0 | 16.0 | +10.0 (+6.4 to +13.9) | clear |
| Growing damage | 1.3 | 2.5 | 5.8 | +3.3 (+1.1 to +6.0) | clear |
| Shock load | 0.3 | 0.6 | 12.7 | +12.2 (+6.8 to +18.0) | clear |
| **Mean** | **3.4** | **4.8** | **12.1** | 2.50 times as far as gentle (1.85 to 3.31) | |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.00 | 0.00 | 0.44 | +0.44 (+0.25 to +0.65) | clear |
| Temporary fatigue | 0.08 | 0.62 | 0.86 | +0.24 (+0.07 to +0.42) | clear |
| Damage + fatigue | 0.00 | 0.21 | 0.60 | +0.39 (+0.19 to +0.58) | clear |
| Sudden weakness | 0.33 | 0.33 | 0.57 | +0.24 (+0.06 to +0.44) | clear |
| Overheating | 0.00 | 0.00 | 0.01 | +0.01 (+0.00 to +0.08) |  |
| Wear | 0.04 | 0.33 | 0.79 | +0.46 (+0.24 to +0.67) | clear |
| Growing damage | 0.00 | 0.00 | 0.29 | +0.29 (+0.12 to +0.50) | clear |
| Shock load | 0.00 | 0.00 | 0.46 | +0.46 (+0.26 to +0.67) | clear |
| **Mean** | **0.06** | **0.19** | **0.50** | pain / gentle 2.69 (1.98 to 3.90) | |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 17 | 33 | 105 | +73 (+39 to +112) | clear |
| Temporary fatigue | 47 | 86 | 172 | +86 (+62 to +111) | clear |
| Damage + fatigue | 22 | 50 | 138 | +87 (+50 to +129) | clear |
| Sudden weakness | 135 | 135 | 179 | +44 (-0 to +92) |  |
| Overheating | 10 | 8 | 115 | +107 (+55 to +162) | clear |
| Wear | 35 | 63 | 166 | +103 (+65 to +144) | clear |
| Growing damage | 13 | 23 | 62 | +39 (+16 to +67) | clear |
| Shock load | 3 | 5 | 131 | +126 (+71 to +185) | clear |
| **Mean** | **35** | **50** | **134** | pain / gentle 2.65 (1.96 to 3.49) | |

**Tracking error, mm from the place**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.3 | 0.3 | 12.7 | +12.4 (+5.5 to +23.3) | clear |
| Temporary fatigue | 0.2 | 0.3 | 6.5 | +6.2 (+3.7 to +10.2) | clear |
| Damage + fatigue | 0.2 | 0.3 | 7.2 | +6.9 (+4.7 to +9.8) | clear |
| Sudden weakness | 14.5 | 5.9 | 20.8 | +15.0 (-4.2 to +45.2) |  |
| Overheating | 0.3 | 0.3 | 32.3 | +32.0 (+18.4 to +47.9) | clear |
| Wear | 0.2 | 0.3 | 6.5 | +6.2 (+3.3 to +11.3) | clear |
| Growing damage | 0.2 | 0.3 | 20.3 | +20.1 (+8.7 to +40.4) | clear |
| Shock load | 0.2 | 0.3 | 4.9 | +4.7 (+1.9 to +13.4) | clear |
| **Mean** | **2.0** | **1.0** | **13.9** |  | |

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Touches the table or itself | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.86 | 0.02 | 0.08 | 0.04 |
| Always gentle | 0.77 | 0.11 | 0.08 | 0.05 |
| Pain policy | 0.58 | 0.11 | 0.10 | 0.21 |

## KUKA iiwa 14, optimization-based control

768 runs, a posture search with a price for pain, no training


**Distance to first failure, m**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 1.5 | 8.8 | 14.2 | +5.4 (+2.3 to +8.9) | clear |
| Temporary fatigue | 3.3 | 14.2 | 20.6 | +6.5 (+4.5 to +8.4) | clear |
| Damage + fatigue | 2.0 | 11.0 | 16.8 | +5.8 (+3.4 to +8.4) | clear |
| Sudden weakness | 14.8 | 15.7 | 20.4 | +4.8 (-0.2 to +9.5) |  |
| Overheating | 0.6 | 0.9 | 11.1 | +10.2 (+5.1 to +15.5) | clear |
| Wear | 3.1 | 18.6 | 21.9 | +3.2 (-0.7 to +7.0) |  |
| Growing damage | 1.2 | 4.3 | 8.5 | +4.1 (+1.2 to +7.5) | clear |
| Shock load | 1.4 | 12.9 | 15.7 | +2.8 (-1.3 to +7.3) |  |
| **Mean** | **3.5** | **10.8** | **16.1** | 1.50 times as far as gentle (1.26 to 1.81) | |

**Mission success over 80 s, 0 to 1**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 0.00 | 0.25 | 0.54 | +0.29 (+0.12 to +0.50) | clear |
| Temporary fatigue | 0.04 | 0.67 | 0.83 | +0.17 (+0.04 to +0.33) | clear |
| Damage + fatigue | 0.00 | 0.42 | 0.75 | +0.33 (+0.17 to +0.54) | clear |
| Sudden weakness | 0.33 | 0.38 | 0.62 | +0.25 (+0.04 to +0.46) | clear |
| Overheating | 0.00 | 0.00 | 0.33 | +0.33 (+0.17 to +0.50) | clear |
| Wear | 0.04 | 0.88 | 0.83 | -0.04 (-0.17 to +0.08) |  |
| Growing damage | 0.00 | 0.08 | 0.33 | +0.25 (+0.04 to +0.46) | clear |
| Shock load | 0.04 | 0.58 | 0.54 | -0.04 (-0.25 to +0.17) |  |
| **Mean** | **0.06** | **0.41** | **0.60** | pain / gentle 1.47 (1.19 to 1.88) | |

**Time to first failure, s**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 16 | 89 | 145 | +56 (+25 to +92) | clear |
| Temporary fatigue | 36 | 145 | 208 | +63 (+43 to +83) | clear |
| Damage + fatigue | 20 | 111 | 171 | +61 (+35 to +88) | clear |
| Sudden weakness | 217 | 190 | 213 | +24 (-14 to +62) |  |
| Overheating | 8 | 10 | 115 | +106 (+53 to +159) | clear |
| Wear | 31 | 187 | 220 | +33 (-5 to +71) |  |
| Growing damage | 12 | 43 | 88 | +45 (+14 to +80) | clear |
| Shock load | 14 | 129 | 156 | +27 (-14 to +70) |  |
| **Mean** | **44** | **113** | **165** | pain / gentle 1.46 (1.24 to 1.73) | |

**Tracking error, mm from the place**

| Failure model | Normal policy | Always gentle | Pain policy | Pain - gentle (95 % interval) | |
|---|---|---|---|---|---|
| Fixed damage | 2.3 | 0.6 | 0.6 | +0.1 (-0.1 to +0.3) |  |
| Temporary fatigue | 3.0 | 0.6 | 0.6 | +0.0 (-0.0 to +0.1) |  |
| Damage + fatigue | 2.8 | 0.6 | 0.5 | -0.0 (-0.1 to +0.0) |  |
| Sudden weakness | 42.1 | 25.4 | 4.9 | -20.5 (-38.4 to -4.2) | clear |
| Overheating | 3.6 | 0.6 | 0.9 | +0.3 (-0.1 to +1.0) |  |
| Wear | 1.5 | 0.6 | 0.5 | -0.1 (-0.1 to -0.0) | clear |
| Growing damage | 2.6 | 0.6 | 1.4 | +0.9 (-0.0 to +2.3) |  |
| Shock load | 4.1 | 0.6 | 0.6 | -0.0 (-0.2 to +0.1) |  |
| **Mean** | **7.7** | **3.7** | **1.3** |  | |

The same search without the pain signal gets 10.4 m: it already avoids high loads, because it has a price for them.

**How the runs end, share of the runs**

| | Weak joint fails | Another joint fails | Touches the table or itself | Still working at the end |
|---|---|---|---|---|
| Normal policy | 0.84 | 0.04 | 0.05 | 0.07 |
| Always gentle | 0.67 | 0.11 | 0.07 | 0.15 |
| Pain policy | 0.45 | 0.11 | 0.13 | 0.31 |
