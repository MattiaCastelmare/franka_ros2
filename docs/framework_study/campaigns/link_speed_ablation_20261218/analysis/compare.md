## S1 (REF = R01 = E0 cell, NO_LINK_SPEED = L01, REF repeat = P02 of tppc_on_off_20261218)

| metric | REF (cap ON) | NO_LINK_SPEED (cap OFF) | OFF − ON | (OFF − ON)/ON | REF repeat | spread \|repeat − REF\| | beyond spread? |
|---|---|---|---|---|---|---|---|
| min truth clearance [m] | 0.122 | 0.123 | +0.001 | +1% | 0.121 | 0.001 | no |
| time below d_safe [s] | 0.00 | 0.00 | +0.00 |  | 0.00 | 0.00 | no |
| max violation [m] | 0.0000 | 0.0000 | +0.0000 |  | 0.0000 | 0.0000 | no |
| integrated violation [m·s] | 0.0000 | 0.0000 | +0.0000 |  | 0.0000 | 0.0000 | no |
| contacts | 0 | 0 | 0 |  | 0 | 0 | no |
| min self-collision clearance [m] | 0.044 | 0.044 | -0.000 | -1% | 0.045 | 0.001 | no |
| min singular value | 0.091 | 0.096 | +0.005 | +5% | 0.046 | 0.045 | no |
| min joint-limit margin [rad] | 0.049 | 0.049 | -0.000 | -0% | 0.049 | 0.001 | no |
| reflex verdict | PASS | PASS | | | PASS | | |
| reflex trips | 0 | 0 | 0 |  | 0 | 0 | no |
| perceived min clearance [m] | 0.065 | 0.057 | -0.009 | -13% | 0.063 | 0.002 | yes |
| RMS distance to path [m] | 0.181 | 0.182 | +0.001 | +0% | 0.166 | 0.015 | no |
| max distance to path [m] | 0.327 | 0.331 | +0.004 | +1% | 0.352 | 0.024 | no |
| within 5 cm of path | 26.2% | 23.4% | -2.8% |  | 31.0% | 4.8% | no |
| on-path forward progress (fraction of nominal) | 0.236 | 0.203 | -0.033 | -14% | 0.268 | 0.032 | yes |
| coverage | 0.31 | 0.33 | +0.03 | +9% | 0.56 | 0.25 | no |
| on-path laps | 1.12 | 0.95 | -0.17 | -15% | 1.25 | 0.13 | yes |
| rejoin mean [s] | 0.62 | 0.62 | -0.01 | -1% | 0.20 | 0.42 | no |
| rejoin max [s] | 0.98 | 1.08 | +0.10 | +10% | 0.60 | 0.38 | no |
| time-tracking RMS [m] | 0.228 | 0.217 | -0.011 | -5% | 0.307 | 0.079 | no |
| max inward retreat in encounters [m] | 0.326 | 0.306 | -0.020 | -6% | 0.316 | 0.010 | yes |
| unnecessary retreat max [m] | 0.000 | 0.000 | +0.000 |  | 0.000 | 0.000 | no |
| unnecessary retreat duration [s] | 0.00 | 0.00 | +0.00 |  | 0.00 | 0.00 | no |
| obstructing encounters | 4 | 4 | 0 | +0% | 3 | 1 | no |
| circumvention / retreat / stop / shortcut / unsafe | 0/4/0/0/0 | 0/4/0/0/0 | | | 0/3/0/0/0 | | |
| tangential share near obstacle | 0.77 | 0.79 | +0.03 | +3% | 0.71 | 0.06 | no |
| encounter progress | 0.48 | 0.52 | +0.04 | +7% | 0.40 | 0.08 | no |
| QP full solve | 100.0% | 100.0% | +0.0% |  | 100.0% | 0.0% | no |
| fallback ticks | 0 | 0 | 0 |  | 0 | 0 | no |
| QP rows mean / max | 33.8 / 54.0 | 25.0 / 32.0 | | | 30.5 / 54.0 | | |
| obstacle rows mean | 21.7 | 21.8 | +0.1 | +0% | 21.6 | 0.2 | no |
| link-speed rows mean | 8.80 | 0.00 | -8.80 | -100% | 6.52 | 2.28 | yes |
| solve time p50 / p99 [ms] | 2.46 / 9.15 | 2.88 / 12.33 | | | 3.00 / 15.68 | | |
| QP rate [Hz] | 100.0 | 99.9 | -0.2 | -0% | 99.7 | 0.4 | no |
| obstacle slack max | 1.50 | 7.56 | +6.06 | +402% | 3.44 | 1.93 | yes |
| obstacle slack active | 27.1% | 32.0% | +4.9% |  | 34.1% | 7.1% | no |
| link-speed slack max | 0.11 | 0.00 | -0.11 | -100% | 1.49 | 1.38 | no |
| requested accel max [rad/s²] | 5.48 | 6.00 | +0.52 | +9% | 6.00 | 0.52 | no |
| requested accel RMS [rad/s²] | 2.10 | 2.46 | +0.36 | +17% | 2.50 | 0.40 | no |
| requested − executed accel RMS / p99 | 0.40 / 1.42 | 0.53 / 2.12 | | | 0.47 / 1.65 | | |
| jerk p50 / p99 [rad/s³] | 9 / 124 | 9 / 139 | | | 10 / 133 | | |
| slew step p99 / max | 0.53 / 1.35 | 0.55 / 2.95 | | | 0.55 / 2.02 | | |
| controller rate clips | 47 | 90 | 43 | +91% | 140 | 93 | no |
| TPPC active (w > 0.05) | 82.9% | 82.3% | -0.6% |  | 81.5% | 1.4% | no |

## M1 (REF = R02 = E0 cell, NO_LINK_SPEED = L02, REF repeat = P04 of tppc_on_off_20261218)

| metric | REF (cap ON) | NO_LINK_SPEED (cap OFF) | OFF − ON | (OFF − ON)/ON | REF repeat | spread \|repeat − REF\| | beyond spread? |
|---|---|---|---|---|---|---|---|
| min truth clearance [m] | 0.159 | 0.097 | -0.062 | -39% | 0.145 | 0.014 | yes |
| time below d_safe [s] | 0.00 | 0.22 | +0.22 |  | 0.00 | 0.00 | yes |
| max violation [m] | 0.0000 | 0.0029 | +0.0029 |  | 0.0000 | 0.0000 | yes |
| integrated violation [m·s] | 0.0000 | 0.0004 | +0.0004 |  | 0.0000 | 0.0000 | yes |
| contacts | 0 | 0 | 0 |  | 0 | 0 | no |
| min self-collision clearance [m] | 0.030 | 0.038 | +0.008 | +27% | 0.033 | 0.003 | yes |
| min singular value | 0.051 | 0.081 | +0.030 | +59% | 0.087 | 0.036 | no |
| min joint-limit margin [rad] | 0.048 | 0.049 | +0.001 | +3% | 0.049 | 0.001 | no |
| reflex verdict | PASS | PASS | | | PASS | | |
| reflex trips | 0 | 0 | 0 |  | 0 | 0 | no |
| perceived min clearance [m] | 0.104 | 0.106 | +0.002 | +2% | 0.098 | 0.006 | no |
| RMS distance to path [m] | 0.223 | 0.168 | -0.055 | -25% | 0.195 | 0.028 | yes |
| max distance to path [m] | 0.559 | 0.372 | -0.186 | -33% | 0.413 | 0.146 | yes |
| within 5 cm of path | 30.6% | 36.0% | +5.4% |  | 38.4% | 7.9% | no |
| on-path forward progress (fraction of nominal) | 0.275 | 0.352 | +0.077 | +28% | 0.373 | 0.098 | no |
| coverage | 1.00 | 0.86 | -0.14 | -14% | 1.00 | 0.00 | yes |
| on-path laps | 1.30 | 1.63 | +0.33 | +25% | 1.74 | 0.43 | no |
| rejoin mean [s] | 1.72 | 1.09 | -0.64 | -37% | 0.96 | 0.76 | no |
| rejoin max [s] | 3.30 | 2.17 | -1.13 | -34% | 1.47 | 1.83 | no |
| time-tracking RMS [m] | 0.310 | 0.232 | -0.078 | -25% | 0.260 | 0.050 | yes |
| max inward retreat in encounters [m] | 0.458 | 0.359 | -0.099 | -22% | 0.371 | 0.087 | yes |
| unnecessary retreat max [m] | 0.340 | 0.355 | +0.015 | +4% | 0.366 | 0.026 | no |
| unnecessary retreat duration [s] | 2.71 | 3.15 | +0.44 | +16% | 3.41 | 0.70 | no |
| obstructing encounters | 3 | 3 | 0 | +0% | 3 | 0 | no |
| circumvention / retreat / stop / shortcut / unsafe | 0/3/0/0/0 | 0/2/0/0/1 | | | 0/3/0/0/0 | | |
| tangential share near obstacle | 0.71 | 0.61 | -0.10 | -14% | 0.66 | 0.05 | yes |
| encounter progress | 0.47 | 0.54 | +0.07 | +14% | 0.54 | 0.06 | yes |
| QP full solve | 100.0% | 100.0% | +0.0% |  | 100.0% | 0.0% | no |
| fallback ticks | 0 | 0 | 0 |  | 0 | 0 | no |
| QP rows mean / max | 33.6 / 53.0 | 24.0 / 32.0 | | | 33.7 / 54.0 | | |
| obstacle rows mean | 21.5 | 21.5 | -0.0 | -0% | 21.4 | 0.0 | no |
| link-speed rows mean | 9.66 | 0.00 | -9.66 | -100% | 9.68 | 0.02 | yes |
| solve time p50 / p99 [ms] | 2.57 / 12.07 | 2.96 / 11.97 | | | 3.08 / 15.05 | | |
| QP rate [Hz] | 99.9 | 99.8 | -0.1 | -0% | 99.9 | 0.0 | yes |
| obstacle slack max | 1.09 | 0.70 | -0.39 | -35% | 0.85 | 0.24 | yes |
| obstacle slack active | 35.4% | 45.3% | +9.9% |  | 36.8% | 1.5% | yes |
| link-speed slack max | 0.38 | 0.00 | -0.38 | -100% | 0.24 | 0.15 | yes |
| requested accel max [rad/s²] | 6.00 | 5.22 | -0.78 | -13% | 5.30 | 0.70 | yes |
| requested accel RMS [rad/s²] | 2.46 | 2.05 | -0.42 | -17% | 2.11 | 0.35 | yes |
| requested − executed accel RMS / p99 | 0.41 / 1.41 | 0.42 / 1.63 | | | 0.41 / 1.43 | | |
| jerk p50 / p99 [rad/s³] | 10 / 140 | 9 / 133 | | | 9 / 147 | | |
| slew step p99 / max | 0.55 / 2.84 | 0.55 / 3.88 | | | 0.57 / 1.88 | | |
| controller rate clips | 108 | 95 | -13 | -12% | 110 | 2 | yes |
| TPPC active (w > 0.05) | 72.0% | 63.7% | -8.3% |  | 67.4% | 4.6% | yes |
