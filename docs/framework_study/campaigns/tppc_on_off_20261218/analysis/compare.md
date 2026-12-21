## S1 (B = P01, T = P02, E0 = R01 = REF without the study log)

| metric | B: HOCBF only | T: HOCBF + TPPC | T − B | (T − B)/B | E0 (REF, earlier run) | \|T − E0\| |
|---|---|---|---|---|---|---|
| min truth clearance [m] | 0.142 | 0.121 | -0.021 | -14% | 0.122 | 0.001 |
| time below d_safe [s] | 0.00 | 0.00 | +0.00 |  | 0.00 | 0.00 |
| max violation [m] | 0.000 | 0.000 | +0.000 |  | 0.000 | 0.000 |
| integrated violation [m·s] | 0.0000 | 0.0000 | +0.0000 |  | 0.0000 | 0.0000 |
| contacts | 0 | 0 | 0 |  | 0 | 0 |
| min self-collision clearance [m] | 0.077 | 0.045 | -0.032 | -42% | 0.044 | 0.001 |
| RMS distance to path [m] | 0.101 | 0.166 | +0.065 | +64% | 0.181 | 0.015 |
| max distance to path [m] | 0.252 | 0.352 | +0.100 | +40% | 0.327 | 0.024 |
| within 5 cm of path | 53.0% | 31.0% | -21.9% |  | 26.2% | 4.8% |
| on-path forward progress (fraction of nominal) | 0.382 | 0.268 | -0.113 | -30% | 0.236 | 0.032 |
| coverage | 0.39 | 0.56 | +0.17 | +43% | 0.31 | 0.25 |
| on-path laps | 1.78 | 1.25 | -0.53 | -30% | 1.12 | 0.13 |
| rejoin mean [s] | 0.42 | 0.20 | -0.22 | -53% | 0.62 | 0.42 |
| rejoin max [s] | 0.53 | 0.60 | +0.07 | +13% | 0.98 | 0.38 |
| time-tracking RMS [m] | 0.189 | 0.307 | +0.118 | +63% | 0.228 | 0.079 |
| max inward retreat in encounters [m] | 0.149 | 0.316 | +0.167 | +112% | 0.326 | 0.010 |
| unnecessary retreat max [m] | 0.000 | 0.000 | +0.000 |  | 0.000 | 0.000 |
| unnecessary retreat duration [s] | 0.00 | 0.00 | +0.00 |  | 0.00 | 0.00 |
| obstructing encounters | 4 | 3 | -1 | -25% | 4 | 1 |
| circumvention / retreat / stop / shortcut / unsafe | 0/4/0/0/0 | 0/3/0/0/0 | | | 0/4/0/0/0 | |
| tangential share near obstacle | 0.71 | 0.71 | -0.00 | -0% | 0.77 | 0.06 |
| encounter progress | 0.26 | 0.40 | +0.14 | +56% | 0.48 | 0.08 |
| skipped path [deg] | 10 | 30 | 20 | +200% | 30 | 0 |
| QP full solve | 100.0% | 100.0% | +0.0% |  | 100.0% | 0.0% |
| fallback ticks | 0 | 0 | 0 |  | 0 | 0 |
| obstacle slack max | 5.70 | 3.44 | -2.27 | -40% | 1.50 | 1.93 |
| obstacle slack active | 41.5% | 34.1% | -7.4% |  | 27.1% | 7.1% |
| jerk p99 [rad/s³] | 87 | 133 | +46 | +53% | 124 | 10 |
| TPPC active (w > 0.05) | – | 81.5% | – |  | 82.9% | 1.4% |

## M1 (B = P03, T = P04, E0 = R02 = REF without the study log)

| metric | B: HOCBF only | T: HOCBF + TPPC | T − B | (T − B)/B | E0 (REF, earlier run) | \|T − E0\| |
|---|---|---|---|---|---|---|
| min truth clearance [m] | 0.059 | 0.145 | +0.086 | +146% | 0.159 | 0.014 |
| time below d_safe [s] | 0.41 | 0.00 | -0.41 | -100% | 0.00 | 0.00 |
| max violation [m] | 0.041 | 0.000 | -0.041 | -100% | 0.000 | 0.000 |
| integrated violation [m·s] | 0.0102 | 0.0000 | -0.0102 | -100% | 0.0000 | 0.0000 |
| contacts | 0 | 0 | 0 |  | 0 | 0 |
| min self-collision clearance [m] | 0.027 | 0.033 | +0.006 | +21% | 0.030 | 0.003 |
| RMS distance to path [m] | 0.184 | 0.195 | +0.011 | +6% | 0.223 | 0.028 |
| max distance to path [m] | 0.373 | 0.413 | +0.039 | +11% | 0.559 | 0.146 |
| within 5 cm of path | 39.4% | 38.4% | -1.0% |  | 30.6% | 7.9% |
| on-path forward progress (fraction of nominal) | 0.384 | 0.373 | -0.011 | -3% | 0.275 | 0.098 |
| coverage | 1.00 | 1.00 | +0.00 | +0% | 1.00 | 0.00 |
| on-path laps | 1.78 | 1.74 | -0.04 | -3% | 1.30 | 0.43 |
| rejoin mean [s] | 0.77 | 0.96 | +0.19 | +24% | 1.72 | 0.76 |
| rejoin max [s] | 1.82 | 1.47 | -0.35 | -19% | 3.30 | 1.83 |
| time-tracking RMS [m] | 0.256 | 0.260 | +0.003 | +1% | 0.310 | 0.050 |
| max inward retreat in encounters [m] | 0.364 | 0.371 | +0.007 | +2% | 0.458 | 0.087 |
| unnecessary retreat max [m] | 0.363 | 0.366 | +0.003 | +1% | 0.340 | 0.026 |
| unnecessary retreat duration [s] | 3.58 | 3.41 | -0.17 | -5% | 2.71 | 0.70 |
| obstructing encounters | 3 | 3 | 0 | +0% | 3 | 0 |
| circumvention / retreat / stop / shortcut / unsafe | 0/2/0/0/1 | 0/3/0/0/0 | | | 0/3/0/0/0 | |
| tangential share near obstacle | 0.62 | 0.66 | +0.04 | +7% | 0.71 | 0.05 |
| encounter progress | 0.51 | 0.54 | +0.02 | +4% | 0.47 | 0.06 |
| skipped path [deg] | 0 | 70 | 70 |  | 0 | 70 |
| QP full solve | 100.0% | 100.0% | +0.0% |  | 100.0% | 0.0% |
| fallback ticks | 0 | 0 | 0 |  | 0 | 0 |
| obstacle slack max | 12.17 | 0.85 | -11.32 | -93% | 1.09 | 0.24 |
| obstacle slack active | 41.1% | 36.8% | -4.2% |  | 35.4% | 1.5% |
| jerk p99 [rad/s³] | 145 | 147 | +2 | +1% | 140 | 7 |
| TPPC active (w > 0.05) | – | 67.4% | – |  | 72.0% | 4.6% |
